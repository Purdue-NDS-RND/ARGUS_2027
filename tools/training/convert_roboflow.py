#!/usr/bin/env python3
"""Turn the 2026 Roboflow export into 2027 masters and the manifest det-2027.1 (DAT-02). No ROS.

  export ROBOFLOW_API_KEY=...          (there is no option for it)
  python3 tools/training/convert_roboflow.py --workspace W --project P --version N --export <new folder> \\
      --originals <the Drive's 2026 flights> --flights flights.yaml --out <new folder> --drive-folder 2026/flights --label-status reviewed

With an export already on the disk leave out --workspace, --project and
--version. It must be the full-frame COCO export, not the tiled one. A Colab
secret named ROBOFLOW_API_KEY is read too, but only from a cell that calls
`main([...])` itself: Colab does not give its secrets to a `!python3` line.

  Class     by its name in the export (CLASS_MAP, --class "name=marker");
            a name nobody mapped stops the conversion.
  Flight    the Jetson's clock started again at 1969 in every flight, so
            frames of different flights share names and stamps. A frame's
            flight is the one where a frame of its original name also looks
            the same (perceptual hash, 6 bits or less); failing that, the
            one original of any name that does. If a frame of another flight
            looks nearly as like it, whatever its name, it is left out, not
            guessed. A flight missing from flights.yaml cannot be noticed:
            look at the frames conversion.json says were placed by looks
            alone.
  Boxes     scaled from the export's pixels to the original 4K frame's. The
            original is the master; the export's own copy is not used.
  Pose      from the flight's telemetry CSV: the data logger's
            (`telemetry_metadata.csv`: its own frames by name, and
            image_grabber's `img_<s>_<ns>.jpg` by the stamp in the name,
            which is the one the logger wrote), or the
            flight controller's (`flight_*_telemetry.csv`, by time), which
            needs the flight's `clock_offset_s`. With neither the frame has
            no height and no pose, and can train but not test.

`flights.yaml`, paths from --originals:

  flights:
    2026-04-09-f29:
      day: 2026-04-09
      frames: 2026-04-09/f29/images
      background: grass                 # grass, asphalt, concrete, dirt, mixed or unknown
      telemetry: 2026-04-09/f29/telemetry_metadata.csv     # may be left out
      camera_info: 2026-04-09/f29/camera_info.yaml         # may be left out: the 2026 calibration, rectified
      clock_offset_s: 1775769310.2      # only for a flight controller's CSV: true time less the frame's
      home_alt_m: 189.0                 # only for a flight controller's CSV; without it, its first row's

The 2026 labels hold markers only, so the dataset is built for `marker`
alone (`labelled_classes`); the other classes' labels come from DAT-09 and
DAT-10. Labels are `unreviewed` until somebody has looked at them and says
so with --label-status.

Written: `<out>/labels.json` (the masters), `<out>/conversion.json` (what
was left out and why), `<out>/dataset` and the manifest. Everything
Roboflow says is printed with its keys removed (redact.py).

Exit code 0 when the manifest is written, 2 when not.
"""

from __future__ import annotations

import argparse
import contextlib
import csv
import io
import json
import logging
import math
import os
import re
import sys
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

REPO = Path(__file__).resolve().parents[2]
if str(Path(__file__).resolve().parent) not in sys.path:
    sys.path.insert(0, str(Path(__file__).resolve().parent))

import build_dataset  # noqa: E402
import det_manifest  # noqa: E402
import det_schema  # noqa: E402
import det_splits  # noqa: E402
import redact  # noqa: E402

KEY_NAME = "ROBOFLOW_API_KEY"
CLASS_MAP = {"kite": "marker", "marker": "marker"}  # the 2026 engine's one class is named "kite" (docs/assets.md)
CALIBRATION = REPO / "src" / "vision_pipeline" / "config" / "arducam_info.yaml"
PICTURES = (".jpg", ".jpeg", ".png")
MARGIN_BITS = 2  # the frame's flight must be this much more like it than another flight's
SAME_BOX_PX = 6.0  # two copies of one frame whose boxes are this close are labelled alike
EDGE_PX = 2.0
EARTH_M = 6371000.0


class ConvertError(ValueError):
    """The conversion cannot be made. The message says why, with no key in it."""


# --- the download --------------------------------------------------------------------------------------------


def api_key() -> str:
    """The Roboflow key, from the environment or from Colab's secrets."""
    key = os.environ.get(KEY_NAME, "").strip()
    if key:
        return key
    try:
        from google.colab import userdata

        key = str(userdata.get(KEY_NAME) or "").strip()
    except Exception:  # noqa: BLE001  (not in Colab, no such secret, or no leave to read it: all the same here)
        key = ""
    if not key:
        raise ConvertError(f"no key: set {KEY_NAME} in the environment, or as a Colab secret (read only when a cell calls this module itself, not from a `!` line). It is never an option or a file here")
    return key


def download(workspace: str, project: str, version: int, dest: Any) -> None:
    """The project's COCO export into `dest`. Nothing it prints or raises has the key in it."""
    key = api_key()
    try:
        from roboflow import Roboflow
    except ImportError:
        raise ConvertError("roboflow is not installed here: it is in Colab, or pip install it in a virtual environment of your own") from None
    said, problem = io.StringIO(), ""
    logged = logging.root.manager.disable
    logging.disable(logging.CRITICAL)  # a log handler made before now writes past the redirection below
    try:
        with contextlib.redirect_stdout(said), contextlib.redirect_stderr(said):
            Roboflow(api_key=key).workspace(workspace).project(project).version(int(version)).download("coco", location=str(dest))
    except BaseException as error:  # noqa: BLE001  (whatever it raises may quote the address with the key; a Ctrl-C's traceback would show the error it interrupted)
        problem = f"{type(error).__name__}: {error}"
    finally:
        logging.disable(logged)
    text = redact.strip_keys(said.getvalue(), [key]).strip()
    if text:
        print(text)
    if problem:
        raise ConvertError(f"Roboflow did not give the export ({redact.strip_keys(problem, [key])})") from None


# --- the export ----------------------------------------------------------------------------------------------


@dataclass
class Exported:
    """One picture of the export: where it is, its original's name, and its boxes in its own pixels."""

    path: Path
    name: str
    width: int
    height: int
    boxes: List[Tuple[str, List[float]]] = field(default_factory=list)  # class, [x, y, width, height]


def original_name(image: Mapping[str, Any]) -> str:
    """The name the frame had before Roboflow's: `img_1_5_jpg.rf.<hash>.jpg` was `img_1_5.jpg`."""
    extra = image.get("extra")
    if isinstance(extra, Mapping) and extra.get("name"):
        return Path(str(extra["name"])).name
    name = Path(str(image["file_name"])).name
    match = re.fullmatch(r"(.+)_(jpe?g|png)\.rf\.[0-9A-Za-z]+\.\w+", name, flags=re.IGNORECASE)
    return f"{match.group(1)}.{match.group(2)}" if match else name


def read_export(folder: Any, class_map: Mapping[str, str]) -> List[Exported]:
    files = sorted(Path(folder).rglob("_annotations.coco.json"))
    if not files:
        raise ConvertError("the export has no _annotations.coco.json: it must be Roboflow's COCO format")
    found, unmapped = [], set()
    for file in files:
        coco = json.loads(file.read_text(encoding="utf-8"))
        names = {category["id"]: str(category["name"]) for category in coco["categories"]}
        records = {image["id"]: Exported(file.parent / image["file_name"], original_name(image), int(image["width"]), int(image["height"])) for image in coco["images"]}
        for note in coco["annotations"]:
            name = names.get(note["category_id"], f"category {note['category_id']}")
            if name not in class_map:
                unmapped.add(name)
                continue
            records[note["image_id"]].boxes.append((class_map[name], [float(value) for value in note["bbox"]]))
        found += list(records.values())
    if unmapped:
        raise ConvertError(f"the export labels {', '.join(sorted(unmapped))}: say what each is with --class \"<name>=<{'|'.join(det_schema.CLASSES)}>\"")
    return found


# --- which flight --------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class Original:
    flight: str
    path: Path
    file_name: str  # from the originals' folder
    bits: int


def _hash(path: Path) -> Optional[int]:
    import cv2

    image = cv2.imread(str(path), cv2.IMREAD_REDUCED_COLOR_2)
    return None if image is None else det_splits.phash(image)


def read_originals(root: Path, flights: Mapping[str, Mapping[str, Any]]) -> List[Original]:
    found = []
    for flight, entry in flights.items():
        folder = root / str(entry["frames"])
        if not folder.is_dir():
            raise ConvertError(f"flight {flight}: its frames' folder {entry['frames']} is not under --originals")
        for path in sorted(folder.rglob("*")):
            if path.suffix.lower() in PICTURES:
                bits = _hash(path)
                if bits is not None:
                    found.append(Original(flight, path, path.relative_to(root).as_posix(), bits))
    if not found:
        raise ConvertError("no original frame was found under --originals")
    return found


def place(record: Exported, bits: int, originals: Sequence[Original]) -> Tuple[Optional[Original], str, int]:
    """(the original frame a picture of the export was made from, how it was told, bits apart), or (None, why it cannot be told, 0)."""
    near = sorted(((det_splits.distance(bits, item.bits), item) for item in originals), key=lambda pair: (pair[0], pair[1].file_name))
    near = [pair for pair in near if pair[0] <= det_splits.MAX_NEAR_BITS]
    if not near:
        return None, "no original looks like it", 0
    named = [pair for pair in near if pair[1].path.name == record.name]
    apart, best = (named or near)[0]
    rival = next((item for distance, item in near if item.flight != best.flight and distance - apart < MARGIN_BITS), None)
    if rival is not None:
        return None, f"it looks like a frame of {best.flight} and one of {rival.flight}", 0
    if named:
        return best, "name and looks", apart
    if len(near) > 1 and near[1][0] - apart < MARGIN_BITS:
        return None, f"it looks like two frames of {best.flight}, and its name is neither's", 0
    return best, "looks alone", apart


# --- pose ----------------------------------------------------------------------------------------------------


def utc_seconds(text: str) -> float:
    """The flight controller CSV's Real_World_Time, which is UTC."""
    return datetime.strptime(text, "%Y-%m-%d %H:%M:%S.%f").replace(tzinfo=timezone.utc).timestamp()


def _quaternion_enu(roll_deg: float, pitch_deg: float, heading_deg: float) -> List[float]:
    """ArduPilot's attitude (nose, right, down; from north, east, down) as MAVROS gives it: nose, left, up from east, north, up."""
    r, p, y = math.radians(roll_deg) / 2.0, -math.radians(pitch_deg) / 2.0, math.radians(90.0 - heading_deg) / 2.0
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy]


Pose = Dict[str, List[float]]


class Telemetry:
    """A flight's poses: `for_frame(name, stamp in ns or None)` gives (pose, stamp), either None when it is not known.

    image_grabber put one stamp in a frame's file name and in the message it
    published, and the data logger wrote that message's stamp: within a
    flight the two are the same number, whatever the clock said.
    """

    def __init__(self, path: Optional[Path], clock_offset_s: Optional[float] = None, home_alt_m: Optional[float] = None) -> None:
        self._by_name: Dict[str, Tuple[Pose, int]] = {}
        self._by_stamp: Dict[int, Pose] = {}
        self._times: List[float] = []
        self._log: List[Tuple[List[float], List[float]]] = []
        self._offset = None if clock_offset_s is None else float(clock_offset_s)
        if path is None:
            return
        with open(path, newline="", encoding="utf-8") as file:
            rows = list(csv.DictReader(file))
        if rows and "filename" in rows[0]:
            for row in rows:
                position = [float(row[key]) for key in ("drone_x", "drone_y", "drone_z")]
                pose = {"position_enu_m": position, "orientation_xyzw": [float(row[key]) for key in ("qx", "qy", "qz", "qw")]}
                stamp_ns = int(row["stamp_sec"]) * 1_000_000_000 + int(row["stamp_nanosec"])
                self._by_name[row["filename"]] = (pose, stamp_ns)
                self._by_stamp[stamp_ns] = pose
        elif rows and "Real_World_Time" in rows[0]:
            first = rows[0]
            lat0, lon0 = float(first["Latitude"]), float(first["Longitude"])
            home = float(first["Altitude_m"]) if home_alt_m is None else float(home_alt_m)
            for row in rows:
                east = math.radians(float(row["Longitude"]) - lon0) * EARTH_M * math.cos(math.radians(lat0))
                north = math.radians(float(row["Latitude"]) - lat0) * EARTH_M
                self._times.append(utc_seconds(row["Real_World_Time"]))
                self._log.append(([east, north, float(row["Altitude_m"]) - home], _quaternion_enu(*(float(row[key]) for key in ("Roll_deg", "Pitch_deg", "Yaw_deg")))))
        else:
            raise ConvertError(f"{path.name} is neither the data logger's CSV nor the flight controller's")

    def for_frame(self, name: str, stamp_ns: Optional[int]) -> Tuple[Optional[Pose], Optional[int]]:
        if name in self._by_name:
            return self._by_name[name]
        if stamp_ns is not None and stamp_ns in self._by_stamp:
            return self._by_stamp[stamp_ns], stamp_ns
        if not self._log or self._offset is None or stamp_ns is None:
            return None, stamp_ns
        when = stamp_ns / 1e9 + self._offset
        if not self._times[0] <= when <= self._times[-1]:
            return None, stamp_ns
        after = next(index for index, moment in enumerate(self._times) if moment >= when)
        before = max(0, after - 1)
        span = self._times[after] - self._times[before]
        share = (when - self._times[before]) / span if span > 0.0 else 0.0
        position = [a + (b - a) * share for a, b in zip(self._log[before][0], self._log[after][0])]
        return {"position_enu_m": position, "orientation_xyzw": self._log[after if share >= 0.5 else before][1]}, stamp_ns


def stamp_in_name(name: str) -> Optional[int]:
    """image_grabber named its frames img_<seconds>_<nanoseconds>.jpg, on its own clock."""
    match = re.fullmatch(r"img_(\d+)_(\d+)\.\w+", name)
    return int(match.group(1)) * 1_000_000_000 + int(match.group(2)) if match else None


def camera_matrix(path: Optional[Path]) -> List[float]:
    """The matrix of a rectified 2026 frame: the session's own camera_info, or the calibration's put through image_grabber's remap."""
    import cv2
    import numpy as np
    import yaml

    if path is not None:
        return [float(value) for value in yaml.safe_load(path.read_text(encoding="utf-8"))["camera_matrix"]["data"]]
    calibration = yaml.safe_load(CALIBRATION.read_text(encoding="utf-8"))
    raw = np.array(calibration["camera_matrix"]["data"], dtype=float).reshape(3, 3)
    size = (int(calibration["image_width"]), int(calibration["image_height"]))
    rectified, _roi = cv2.getOptimalNewCameraMatrix(raw, np.array(calibration["distortion_coefficients"]["data"], dtype=float), size, 0, size)
    return [float(value) for value in rectified.flatten()]


# --- the conversion ------------------------------------------------------------------------------------------


@dataclass
class Conversion:
    master: Dict[str, Any]
    unresolved: List[Tuple[str, str]] = field(default_factory=list)  # (the export's file, why it was left out)
    repeats: int = 0  # copies of a frame already taken, with the same boxes
    slivers: int = 0  # boxes of targets under 30% in view
    without_pose: int = 0
    placed: Dict[str, Dict[str, Any]] = field(default_factory=dict)  # the original's name: the export's, how it was told and how many bits apart

    def summary(self) -> str:
        return (f"{len(self.master['images'])} frames, {len(self.master['annotations'])} boxes; left out: {len(self.unresolved)} frame(s) not placed, {self.repeats} repeat(s), "
                f"{self.slivers} box(es) under 30% in view; {self.without_pose} frame(s) without a pose; {sum(entry['how'] == 'looks alone' for entry in self.placed.values())} by looks alone")  # fmt: skip


def _to_master(boxes: Sequence[Tuple[str, List[float]]], width: int, height: int) -> List[Tuple[str, List[float], bool, Optional[float]]]:
    """(class, box in the 4K frame, cut off, share in view) for each box, kept to the frame."""
    full_w, full_h = det_schema.MASTER_SIZE
    made = []
    for class_id, (x, y, w, h) in boxes:
        x0, x1 = max(0.0, x * full_w / width), min(float(full_w), (x + w) * full_w / width)
        y0, y1 = max(0.0, y * full_h / height), min(float(full_h), (y + h) * full_h / height)
        if x1 - x0 <= 0.0 or y1 - y0 <= 0.0:
            continue
        cut = x0 <= EDGE_PX or y0 <= EDGE_PX or x1 >= full_w - EDGE_PX or y1 >= full_h - EDGE_PX
        # A marker is square, so the share in view of one cut by one edge is about its short side over its long one. In a
        # corner of the frame that does not hold: such a frame is left out before this (in_a_corner).
        share = min(x1 - x0, y1 - y0) / max(x1 - x0, y1 - y0) if cut else None
        made.append((class_id, [x0, y0, x1 - x0, y1 - y0], cut, share))
    return sorted(made, key=lambda item: item[1])


def in_a_corner(box: Sequence[float]) -> bool:
    """Whether a box of the 4K frame reaches two edges that meet."""
    full_w, full_h = det_schema.MASTER_SIZE
    x, y, w, h = box
    return (x <= EDGE_PX or x + w >= full_w - EDGE_PX) and (y <= EDGE_PX or y + h >= full_h - EDGE_PX)


def _alike(first: Sequence[Any], second: Sequence[Any]) -> bool:
    return len(first) == len(second) and all(a[0] == b[0] and all(abs(p - q) <= SAME_BOX_PX for p, q in zip(a[1], b[1])) for a, b in zip(first, second))


def convert(export: Any, originals: Any, flights: Mapping[str, Mapping[str, Any]], class_map: Optional[Mapping[str, str]] = None, label_status: str = "unreviewed") -> Conversion:
    root = Path(originals)
    records = read_export(export, {**CLASS_MAP, **(class_map or {})})
    known = read_originals(root, flights)
    telemetry = {flight: Telemetry(root / str(entry["telemetry"]) if entry.get("telemetry") else None, entry.get("clock_offset_s"), entry.get("home_alt_m")) for flight, entry in flights.items()}
    matrices = {flight: camera_matrix(root / str(entry["camera_info"]) if entry.get("camera_info") else None) for flight, entry in flights.items()}
    unresolved: List[Tuple[str, str]] = []
    placed: Dict[str, Tuple[Original, Any, str]] = {}
    contested: Dict[str, str] = {}
    told: Dict[str, Dict[str, Any]] = {}
    repeats = 0
    for record in records:
        label = record.path.name
        if record.width * 9 != record.height * 16:
            unresolved.append((label, f"it is {record.width} x {record.height}, not a full frame's shape: a tile, or squeezed in the export"))
            continue
        bits = _hash(record.path)
        if bits is None:
            unresolved.append((label, "its picture is not in the export"))
            continue
        original, how, apart = place(record, bits, known)
        if original is None:
            unresolved.append((label, how))
            continue
        boxes = _to_master(record.boxes, record.width, record.height)
        if any(in_a_corner(box) for _class, box, _cut, _share in boxes):
            unresolved.append((label, "a box is in the frame's corner: how much of its marker is in view cannot be told from it"))
            continue
        if original.file_name not in placed:
            placed[original.file_name] = (original, boxes, label)
            told[original.file_name] = {"export": label, "how": how, "bits": apart}
        elif _alike(placed[original.file_name][1], boxes):
            repeats += 1
        else:
            contested[original.file_name] = label
    for file_name, label in contested.items():
        unresolved.append((label, f"{file_name} is labelled twice, differently (also {placed.pop(file_name)[2]})"))

    result = Conversion({"info": det_schema.info(), "flights": [{"id": flight, "day": str(entry["day"])} for flight, entry in flights.items()], "categories": det_schema.categories(), "images": [], "annotations": []}, unresolved, repeats, placed={name: told[name] for name in sorted(placed)})  # fmt: skip
    for number, file_name in enumerate(sorted(placed), start=1):
        original, boxes, _label = placed[file_name]
        pose, stamp_ns = telemetry[original.flight].for_frame(original.path.name, stamp_in_name(original.path.name))
        result.without_pose += pose is None
        height = pose["position_enu_m"][2] if pose is not None else None
        result.master["images"].append({
            "id": number, "file_name": file_name, "width": det_schema.MASTER_SIZE[0], "height": det_schema.MASTER_SIZE[1], "flight_id": original.flight,
            "capture_ns": stamp_ns if stamp_ns is not None and stamp_ns >= 0 else None, "height_m": height if height is not None and height > 0.0 else None, "pose": pose, "rectified": True,
            "K": matrices[original.flight], "source": "real", "label_status": label_status, "labelled_classes": ["marker"],
            "background": str(flights[original.flight].get("background", "unknown")), "marker_layout": det_schema.MARKER_LAYOUT,
        })  # fmt: skip
        for class_id, box, cut, share in boxes:
            if share is not None and share < det_schema.MIN_VISIBLE:
                result.slivers += 1
                continue
            result.master["annotations"].append({"id": len(result.master["annotations"]) + 1, "image_id": number, "category_id": det_schema.CLASSES.index(class_id) + 1, "bbox": box, "area": box[2] * box[3],
                                                 "iscrowd": 0, "truncated": cut, "visible_fraction": share, "digit": None, "rotation_deg": None, "corners": None})  # fmt: skip
    return result


def read_flights(path: Any) -> Dict[str, Dict[str, Any]]:
    import yaml

    try:
        flights = (yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}).get("flights")
    except (OSError, yaml.YAMLError, AttributeError) as error:
        raise ConvertError(f"the flights' file could not be read ({type(error).__name__})") from None
    if not isinstance(flights, dict) or not flights:
        raise ConvertError("the flights' file has no 'flights'")
    for flight, entry in flights.items():
        missing = [key for key in ("day", "frames") if not (isinstance(entry, dict) and entry.get(key))]
        if missing:
            raise ConvertError(f"flight {flight} needs {' and '.join(missing)}")
    return {str(flight): entry for flight, entry in flights.items()}


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Turn the 2026 Roboflow export into 2027 masters and a manifest (DAT-02).", allow_abbrev=False)
    parser.add_argument("--workspace")
    parser.add_argument("--project")
    parser.add_argument("--version", type=int)
    parser.add_argument("--export", required=True, help="the export's folder; with --workspace, --project and --version it is downloaded there")
    parser.add_argument("--originals", required=True, help="the 2026 flights' folder, as on the team Drive")
    parser.add_argument("--flights", required=True, help="flights.yaml: each flight's day, frames and telemetry")
    parser.add_argument("--out", required=True, help="a new folder, outside the repo")
    parser.add_argument("--class", dest="classes", action="append", default=[], metavar="NAME=CLASS", help="what a class of the export is here; may be given again")
    parser.add_argument("--label-status", choices=det_schema.LABEL_STATUSES, default="unreviewed", help="what a person has done with the labels: only reviewed ones are built into a dataset")
    parser.add_argument("--leave-out-unplaced", action="store_true", help="go on without the frames that could not be placed")
    parser.add_argument("--id", default="det-2027.1")
    parser.add_argument("--test-days", nargs="*", default=[])
    parser.add_argument("--drive-folder", required=True, help="the originals' folder on the team Drive, for the manifest")
    parser.add_argument("--manifests", default=str(det_manifest.FOLDER), help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    try:
        class_map = dict(item.split("=", 1) for item in args.classes if "=" in item)
        if len(class_map) != len(args.classes) or any(value not in det_schema.CLASSES for value in class_map.values()):
            raise ConvertError(f"--class is NAME=CLASS, with one of {', '.join(det_schema.CLASSES)}")
        asked = [args.workspace, args.project, args.version]
        if any(asked):
            if not all(asked):
                raise ConvertError("--workspace, --project and --version go together")
            download(args.workspace, args.project, args.version, build_dataset.outside_the_repo(args.export))
        out = build_dataset.outside_the_repo(args.out)
        out.mkdir(parents=True, exist_ok=True)
        result = convert(args.export, args.originals, read_flights(args.flights), class_map, args.label_status)
        (out / "labels.json").write_text(json.dumps(result.master, indent=1) + "\n", encoding="utf-8")
        (out / "conversion.json").write_text(json.dumps({"summary": result.summary(), "left_out": result.unresolved, "placed": result.placed}, indent=1) + "\n", encoding="utf-8")
        print(result.summary())
        for name, why in result.unresolved[:20]:
            print(f"  {name}: {why}")
        if result.unresolved and not args.leave_out_unplaced:
            raise ConvertError(f"{len(result.unresolved)} frame(s) could not be placed (conversion.json lists them): put their flights in the flights' file, or go on without them with --leave-out-unplaced")
        built = build_dataset.build(out / "labels.json", args.originals, out / "dataset", args.id, args.test_days, classes=["marker"], manifests=args.manifests, drive_folder=args.drive_folder)
    except (ConvertError, build_dataset.BuildError, det_schema.SchemaError, det_splits.SplitError, det_manifest.ManifestError) as error:
        print(f"convert_roboflow: {redact.strip_keys(str(error))}", file=sys.stderr)
        return 2
    print(built.summary())
    print(f"manifest: {built.manifest_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
