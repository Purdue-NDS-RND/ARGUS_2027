"""The detection dataset's rules (DAT-01): what a master label file holds, and what is wrong with one. No ROS.

A master is COCO JSON about full 3840 x 2160 frames, with the fields below
added. `problems` lists everything in it that breaks a rule. README.md says
the same for the person who labels.

  Classes   the detection contract's own names (FND-02), in the order the
            detector is trained on them.
  Boxes     a marker's box is round its printed area; a bullseye's or a
            green X's round the whole mat; a bucket's round rim and handle.
  Cut off   a target over the frame's edge is labelled when at least 30% of
            it is in view, with `truncated: true` and its box round the part
            in view. Its corners may lie outside the frame.
  Corners   four, in the 4K frame's pixels, clockwise from the top left of
            the marker as its digit stands. `rotation_deg` is how far the
            digit is turned clockwise in the picture.
  Digit     the rules (Rev 1, page 15) print it in the right-hand white
            triangle, underlined, as on the 2026 plate: between corners 1
            and 2, with the plate's centre as the triangle's third corner.
"""

from __future__ import annotations

import json
import math
import re
import sys
from pathlib import Path, PurePosixPath
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

CORE = Path(__file__).resolve().parents[2] / "src" / "drone_mission_core"
if str(CORE) not in sys.path:  # every script here comes through this module, and most are run by themselves
    sys.path.insert(0, str(CORE))

from drone_mission_core import detection_contract as contract  # noqa: E402

CLASSES = ("marker", "boundary_marker", "bullseye", "green_x", "bucket")
if not set(CLASSES) <= set(contract.CLASSES):
    raise ImportError(f"the dataset's classes {CLASSES} are not all on the detection contract {contract.CLASSES}")
PLATES = ("marker", "boundary_marker")  # the two that may be trained as one
MARKER_CLASSES = ("separate", "merged")
MASTER_SIZE = (3840, 2160)
SCHEMA_VERSION = 1
MARKER_LAYOUT = "digit_right_underlined"
MARKER_LAYOUTS = (MARKER_LAYOUT, "digit_centred", "none")  # "none": no numbered marker in the frame
SOURCES = ("real", "synth_p1", "synth_blender", "sam3")
LABEL_STATUSES = ("unreviewed", "reviewed", "hand_checked")
BACKGROUNDS = ("grass", "asphalt", "concrete", "dirt", "mixed", "unknown")
UNREADABLE = "unreadable"
MIN_VISIBLE = 0.30
BOX_TOLERANCE_PX, BOX_TOLERANCE_SHARE = 4.0, 0.02  # how far a box may be from its corners (the lens bows a large target's edges)
ROTATION_TOLERANCE_DEG = 5.0
IMAGE_FIELDS = ("id", "file_name", "width", "height", "flight_id", "capture_ns", "height_m", "pose", "rectified", "K", "source", "label_status", "labelled_classes", "background", "marker_layout")
OBJECT_FIELDS = ("id", "image_id", "category_id", "bbox", "truncated", "visible_fraction", "digit", "rotation_deg", "corners")


class SchemaError(ValueError):
    """The labels break the dataset's rules. The message says which."""


def trained_classes(marker_classes: str, classes: Sequence[str] = CLASSES) -> Tuple[str, ...]:
    """The classes the detector is trained on, in the order of its class numbers."""
    if marker_classes not in MARKER_CLASSES:
        raise SchemaError(f"the marker classes are separate or merged, not {marker_classes!r}")
    unknown = [name for name in classes if name not in CLASSES]
    if unknown or not classes:
        raise SchemaError(f"the dataset's classes are {', '.join(CLASSES)}; got {list(classes)}")
    wanted = {trained_as(name, marker_classes) for name in classes}
    return tuple(name for name in CLASSES if name in wanted)


def trained_as(class_id: str, marker_classes: str) -> str:
    """The class an object of `class_id` is given to the detector as."""
    return "marker" if marker_classes == "merged" and class_id in PLATES else class_id


def info() -> Dict[str, Any]:
    return {"schema": SCHEMA_VERSION, "description": "ARGUS detection masters: full frames, boxes in full-frame pixels"}


def categories() -> List[Dict[str, Any]]:
    return [{"id": number, "name": name} for number, name in enumerate(CLASSES, start=1)]


def load(path: Any) -> Dict[str, Any]:
    """The master at `path`. Raises SchemaError with every problem in it."""
    try:
        master = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        raise SchemaError(f"{path} could not be read as JSON ({error})") from error
    found = problems(master)
    if found:
        raise SchemaError(f"{path}: {len(found)} problem(s):\n  " + "\n  ".join(found))
    return master


# --- geometry ------------------------------------------------------------------------------------------------


def _area(polygon: np.ndarray) -> float:
    """Signed: above zero for corners that go clockwise in a picture (y down)."""
    x, y = polygon[:, 0], polygon[:, 1]
    return float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1))) / 2.0


def _clip(polygon: np.ndarray, width: float, height: float) -> np.ndarray:
    """The part of a convex polygon inside the frame (Sutherland-Hodgman, one edge at a time)."""
    for axis, limit, sign in ((0, 0.0, 1.0), (0, float(width), -1.0), (1, 0.0, 1.0), (1, float(height), -1.0)):
        kept: List[np.ndarray] = []
        for start, end in zip(polygon, np.roll(polygon, -1, axis=0)):
            a, b = sign * (start[axis] - limit), sign * (end[axis] - limit)
            if a >= 0.0:
                kept.append(start)
            if (a >= 0.0) != (b >= 0.0):
                kept.append(start + (end - start) * (a / (a - b)))
        if len(kept) < 3:
            return np.zeros((0, 2))
        polygon = np.array(kept)
    return polygon


def visible_fraction(corners: Sequence[Sequence[float]], width: float, height: float) -> float:
    """The share of the target's area inside the frame."""
    polygon = np.asarray(corners, dtype=float)
    inside = _clip(polygon, width, height)
    whole = abs(_area(polygon))
    return abs(_area(inside)) / whole if len(inside) and whole > 0.0 else 0.0


def rotation_from_corners(corners: Sequence[Sequence[float]]) -> float:
    """Degrees the marker is turned clockwise in the picture, 0 to 360, from the edge above its digit."""
    points = np.asarray(corners, dtype=float)
    along = (points[1] - points[0]) + (points[2] - points[3])
    return math.degrees(math.atan2(along[1], along[0])) % 360.0


def digit_is_on_the_right(image: np.ndarray, corners: Sequence[Sequence[float]]) -> bool:
    """Whether the plate, stood up by its corners, has ink in a white right-hand triangle and none like it in the left-hand one.

    False is how corners that start at the wrong corner look, and a marker
    whose digit is not where the rules print it.
    """
    import cv2

    side = 96
    warp = cv2.getPerspectiveTransform(np.float32(corners), np.float32([[0, 0], [side, 0], [side, side], [0, side]]))
    plate = cv2.cvtColor(cv2.warpPerspective(image, warp, (side, side), flags=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
    _level, ink = cv2.threshold(plate, 0, 1, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU)
    steps = (np.arange(side) + 0.5) / side - 0.5
    x, y = np.meshgrid(steps, steps)
    # Clear of the triangles' edges (their drawn steps, a pixel of labelling error) and of the plate's own.
    right = (x - np.abs(y) > 0.06) & (x < 0.46)
    left = right[:, ::-1]
    return bool(0.05 < ink[right].mean() < 0.65 and ink[right].mean() > ink[left].mean() + 0.05)


# --- the rules -----------------------------------------------------------------------------------------------


def _number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _numbers(value: Any, count: int) -> bool:
    return isinstance(value, (list, tuple)) and len(value) == count and all(_number(item) for item in value)


def relative_path_problem(path: Any) -> str:
    """Why `path` is not a plain path under a folder ("" when it is): no address, no way out of the folder."""
    if not isinstance(path, str) or not path.strip():
        return "is not a path"
    parts = PurePosixPath(path).parts
    if any(mark in path for mark in ("://", "?", "\\")) or path.startswith(("/", "~")) or ".." in parts:
        return "is not a plain path under the frames' folder"
    return ""


def _image_problems(image: Dict[str, Any], flights: Dict[str, Any]) -> List[str]:
    found = []
    if (image["width"], image["height"]) != MASTER_SIZE:
        found.append(f"is {image['width']} x {image['height']}: a master is the full 3840 x 2160 frame, not a tile or a shrunk copy")
    if relative_path_problem(image["file_name"]):
        found.append(f"file_name {relative_path_problem(image['file_name'])}")
    if image["flight_id"] not in flights:
        found.append(f"flight {image['flight_id']!r} is not in the file's flights")
    if image["capture_ns"] is not None and (isinstance(image["capture_ns"], bool) or not isinstance(image["capture_ns"], int) or image["capture_ns"] < 0):
        found.append(f"capture_ns {image['capture_ns']!r} is not whole nanoseconds")
    if image["height_m"] is not None and not (_number(image["height_m"]) and image["height_m"] > 0.0):
        found.append(f"height_m {image['height_m']!r} is not a height above the ground, or null")
    pose = image["pose"]
    if pose is not None and not (isinstance(pose, dict) and _numbers(pose.get("position_enu_m"), 3) and _numbers(pose.get("orientation_xyzw"), 4)):
        found.append("pose is not null or {position_enu_m: [3 numbers], orientation_xyzw: [4 numbers]}")
    if not isinstance(image["rectified"], bool):
        found.append("rectified is not true or false")
    if image["K"] is not None and not (_numbers(image["K"], 9) and image["K"][0] > 0.0 and image["K"][4] > 0.0):
        found.append("K is not null or the nine numbers of the camera matrix")
    for field, allowed in (("source", SOURCES), ("label_status", LABEL_STATUSES), ("background", BACKGROUNDS), ("marker_layout", MARKER_LAYOUTS)):
        if image[field] not in allowed:
            found.append(f"{field} {image[field]!r} is not one of {', '.join(allowed)}")
    if not isinstance(image["labelled_classes"], list) or any(name not in CLASSES for name in image["labelled_classes"]):
        found.append(f"labelled_classes {image['labelled_classes']!r} is not a list of {', '.join(CLASSES)}")
    if str(image["source"]).startswith("synth") and image["marker_layout"] == "digit_centred":
        found.append("marker_layout is digit_centred: the rules print the digit in the right-hand white triangle, and a drawn marker must too")
    return found


def _object_problems(note: Dict[str, Any], class_id: str, image: Dict[str, Any]) -> List[str]:
    found = []
    width, height = MASTER_SIZE
    if class_id not in (image["labelled_classes"] or []):
        found.append(f"is a {class_id}, which is not among its labelled_classes")
    if class_id == "marker" and image["marker_layout"] == "none":
        found.append("is a marker, and its frame's marker_layout is none: say where its digit is printed")
    digit = note["digit"]
    if digit is not None:
        if class_id != "marker":
            found.append(f"digit {digit!r} on a {class_id}: only a numbered marker has one")
        elif digit != UNREADABLE and (isinstance(digit, bool) or not isinstance(digit, int) or not 0 <= digit <= 9):
            found.append(f"digit {digit!r} is not 0 to 9, 'unreadable' or null")
    if not isinstance(note["truncated"], bool):
        found.append("truncated is not true or false")
    box = note["bbox"]
    if not (_numbers(box, 4) and box[2] > 0.0 and box[3] > 0.0 and box[0] >= -1.0 and box[1] >= -1.0 and box[0] + box[2] <= width + 1.0 and box[1] + box[3] <= height + 1.0):
        return found + [f"bbox {box!r} is not [x, y, width, height] inside the frame"]
    corners, visible = note["corners"], note["visible_fraction"]
    if corners is None:
        at_edge = box[0] <= 1.0 or box[1] <= 1.0 or box[0] + box[2] >= width - 1.0 or box[1] + box[3] >= height - 1.0
        if at_edge and note["truncated"] is False:
            found.append("the box reaches the frame's edge and truncated is false")
        if note["truncated"] is True and not (_number(visible) and 0.0 < visible <= 1.0):
            found.append("a cut-off target without corners needs visible_fraction, the share of it in view")
        if note["rotation_deg"] is not None and not _number(note["rotation_deg"]):
            found.append("rotation_deg is not a number or null")
    else:
        if not (isinstance(corners, list) and len(corners) == 4 and all(_numbers(point, 2) for point in corners)):
            return found + ["corners is not null or four [x, y] points"]
        points = np.asarray(corners, dtype=float)
        if _area(points) <= 0.0:
            return found + ["corners do not go clockwise from the top left of the marker as its digit stands"]
        visible = visible_fraction(corners, width, height)
        if (visible < 0.999) != bool(note["truncated"]):
            found.append(f"truncated is {note['truncated']} and its corners put {100.0 * visible:.0f}% of it in view")
        inside = _clip(points, width, height)
        if len(inside):
            bounds = np.concatenate([inside.min(axis=0), inside.max(axis=0)])
            tolerance = max(BOX_TOLERANCE_PX, BOX_TOLERANCE_SHARE * float((bounds[2:] - bounds[:2]).max()))
            if np.abs(bounds - [box[0], box[1], box[0] + box[2], box[1] + box[3]]).max() > tolerance:
                found.append("the box is not round its corners: a marker's box is round the printed area in view")
        rotation = note["rotation_deg"]
        if rotation is not None:
            if not _number(rotation) or abs((rotation - rotation_from_corners(corners) + 180.0) % 360.0 - 180.0) > ROTATION_TOLERANCE_DEG:
                found.append(f"rotation_deg {rotation!r} is not what its corners give ({rotation_from_corners(corners):.0f})")
    if note["truncated"] is True and _number(visible) and visible < MIN_VISIBLE:
        found.append(f"{100.0 * visible:.0f}% of it is in view: a target is labelled from 30% on")
    return found


def problems(master: Dict[str, Any]) -> List[str]:
    """Everything in the master that breaks a rule, each with the image or annotation it is about."""
    for key in ("info", "flights", "categories", "images", "annotations"):
        if key not in master:
            return [f"the file has no '{key}'"]
    found: List[str] = []
    if master["info"].get("schema") != SCHEMA_VERSION:
        found.append(f"info.schema is {master['info'].get('schema')!r}, not {SCHEMA_VERSION}")
    if master["categories"] != categories():
        found.append(f"categories are not the dataset's own: {categories()}")
    flights = {flight.get("id"): flight for flight in master["flights"]}
    for flight in master["flights"]:
        if not flight.get("id") or not (isinstance(flight.get("day"), str) and re.fullmatch(r"20\d\d-[01]\d-[0-3]\d", flight["day"])):
            found.append(f"flight {flight!r} needs an id, and its day as YYYY-MM-DD: whole days are held out by their name")
    if len(flights) != len(master["flights"]):
        found.append("two flights have one id")
    names = {category["id"]: category["name"] for category in categories()}
    images: Dict[Any, Dict[str, Any]] = {}
    seen_files = set()
    for image in master["images"]:
        label = f"image {image.get('id')} ({image.get('file_name')})"
        missing = [field for field in IMAGE_FIELDS if field not in image]
        if missing:
            found.append(f"{label}: no {', '.join(missing)}")
            continue
        if image["id"] in images or image["file_name"] in seen_files:
            found.append(f"{label}: its id or file_name is used twice")
        images[image["id"]] = image
        seen_files.add(image["file_name"])
        found += [f"{label}: {problem}" for problem in _image_problems(image, flights)]
    seen = set()
    for note in master["annotations"]:
        label = f"annotation {note.get('id')} (image {note.get('image_id')})"
        missing = [field for field in OBJECT_FIELDS if field not in note]
        if missing:
            found.append(f"{label}: no {', '.join(missing)}")
            continue
        if note["id"] in seen:
            found.append(f"{label}: its id is used twice")
        seen.add(note["id"])
        if note["category_id"] not in names:
            found.append(f"{label}: category {note['category_id']!r} is not one of the file's")
        elif note["image_id"] not in images:
            found.append(f"{label}: its image is not in the file, or is not whole")
        else:
            found += [f"{label}: {problem}" for problem in _object_problems(note, names[note["category_id"]], images[note["image_id"]])]
    return found


def class_of(note: Dict[str, Any]) -> str:
    return CLASSES[int(note["category_id"]) - 1]


def objects_by_image(master: Dict[str, Any]) -> Dict[Any, List[Dict[str, Any]]]:
    grouped: Dict[Any, List[Dict[str, Any]]] = {image["id"]: [] for image in master["images"]}
    for note in master["annotations"]:
        grouped[note["image_id"]].append(note)
    return grouped


def footprint_m(box_width_px: float, box_height_px: float, height_m: float, K: Optional[Sequence[float]]) -> Optional[float]:
    """The box's size on the ground seen from straight above: the geometric mean of its sides. None without a camera matrix."""
    if K is None:
        return None
    return math.sqrt((box_width_px * height_m / float(K[0])) * (box_height_px * height_m / float(K[4])))
