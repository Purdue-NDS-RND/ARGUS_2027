#!/usr/bin/env python3
"""Score a model on a manifest's held-out frames (DAT-05). No ROS; Ultralytics runs the model.

  python3 tools/training/eval.py --model det-y26n-1 --file <run id>.engine --manifest det-2027.2 --split test --mode full \\
      --images <the frames> --labels <master labels.json> [--flights truth.yaml] --out full.json
  python3 tools/training/eval.py --compare full.json tiled.json merged.json

`--file` is the model's weights, or one of its engines (on the Jetson): its
sha256 must be on the model's registry entry. The frames and labels must be
the manifest's, and none of the flights may be one the model was trained on.

  full     the frame shrunk once, as the flight node does
  tiled    the 16 windows of features.loc_tiling and the second pass
  merged   both, one box for what both found

Every mode's boxes are put in the 4K frame's pixels and held to the same
labels. A class is scored only in the frames somebody looked for it in. The
operating point is the flight's own confidence, 0.25; a box is right at IoU
0.5. A model whose two marker classes were merged has them split again by
size on the ground: over 0.9 m is a boundary marker.

`--flights` adds the mission's own measure from logged surveys and the
places the markers were laid at (det_mission.py).

`--compare` lays reports of one test side by side. promote.py takes the
`full` report. Exit code 0 when done, 2 when refused.
"""

from __future__ import annotations

import argparse
import json
import sys
from collections import Counter, defaultdict
from dataclasses import replace
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

REPO = Path(__file__).resolve().parents[2]
for folder in (Path(__file__).resolve().parent, *(REPO / "src" / package for package in ("argus_localisation", "drone_mission_core"))):
    if str(folder) not in sys.path:
        sys.path.insert(0, str(folder))

import det_manifest  # noqa: E402
import det_metrics  # noqa: E402
import det_schema  # noqa: E402
import registry as registry_tool  # noqa: E402
import train  # noqa: E402
from argus_localisation import model_registry, pipeline, shrink, tiling  # noqa: E402
from argus_localisation.engine import EngineDetector  # noqa: E402
from drone_mission_core.detection_contract import Detection  # noqa: E402
from parity import AtInputShape  # noqa: E402

MODES = ("full", "tiled", "merged")
CURVE_CONFIDENCE = 0.001  # low, so that the whole curve of precision over recall is there
BOUNDARY_OVER_M = 0.9
HEIGHTS_M = (0.0, 7.6, 9.1, 10.7, 12.2, 15.2, 20.0, 30.0)  # 25, 30, 35, 40 and 50 ft, and on to the drop's height
SIZES_PX = (0, 60, 90, 120, 180, 300, 600)  # the box's side in the 4K frame
MARKERS = ("marker", "boundary_marker")

Predict = Callable[[Any, Optional[float], Any], List[Detection]]


class EvalError(RuntimeError):
    """The model could not be scored on this. The message says why."""


def split_by_size(found: Detection, height_m: Optional[float], K: Any) -> Detection:
    """A merged marker as the kind its size on the ground makes it."""
    size = None if height_m is None else det_schema.footprint_m(found.width, found.height, height_m, K)
    if size is None:
        raise EvalError("a frame has no height or camera matrix: merged markers cannot be told apart in it")
    return replace(found, class_id="boundary_marker" if size > BOUNDARY_OVER_M + 1e-9 else "marker")


def predictor(model: Any, classes: Sequence[str], marker_classes: str, mode: str) -> Predict:
    """What finds the objects of a 4K frame in one of the modes, in that frame's pixels."""
    detector = EngineDetector(AtInputShape(model), classes, CURVE_CONFIDENCE)

    def predict(frame: Any, height_m: Optional[float], K: Any) -> List[Detection]:
        size, found = (frame.shape[1], frame.shape[0]), []
        if mode in ("full", "merged"):
            found += [shrink.to_full_resolution(item, size) for item in detector.detect(shrink.shrink_for_detector(frame), 0)]
        if mode in ("tiled", "merged"):
            for window in tiling.windows_for(frame.shape, shrink.DETECTOR_SIZE):
                found += [tiling.from_tile(item, window) for item in detector.detect(tiling.cut(frame, window), 0)]
            found = tiling.merge(found)
        return [split_by_size(item, height_m, K) if item.class_id == "marker" else item for item in found] if marker_classes == "merged" else found

    return predict


def _bands(edges: Sequence[float], unit: str, values: Sequence[Tuple[float, bool]], last_closed: bool = False) -> List[Dict[str, Any]]:
    """Objects and how many were found, by band; bands with no object are left out. The last band has no top."""
    counts: Dict[int, List[bool]] = defaultdict(list)
    for value, hit in values:
        band = sum(value >= edge for edge in edges) - 1
        if last_closed and value == edges[-1]:
            band -= 1
        counts[band].append(hit)
    return [
        {f"from_{unit}": edges[band], f"to_{unit}": edges[band + 1] if band + 1 < len(edges) else None, "objects": len(hits), "found": sum(hits), "recall": sum(hits) / len(hits)}
        for band, hits in sorted(counts.items())
    ]


def score(predict: Predict, images: Sequence[Dict[str, Any]], notes: Sequence[Dict[str, Any]], frames: Any, classes: Sequence[str]) -> Dict[str, Any]:
    """Everything counted at detection level over these frames, against their labels."""
    import cv2

    by_image: Dict[Any, List[Dict[str, Any]]] = defaultdict(list)
    for note in notes:
        by_image[note["image_id"]].append(note)
    curves: Dict[str, Tuple[list, list]] = {name: ([], []) for name in classes}
    objects: Dict[str, List[Tuple[Optional[float], float, bool]]] = {name: [] for name in classes}  # height, side, found
    right, wrong, not_looked_for = Counter(), Counter(), Counter()
    mixed = {"marker_as_boundary_marker": 0, "boundary_marker_as_marker": 0}
    grounds: Dict[str, List[int]] = defaultdict(list)
    for image in images:
        frame = cv2.imread(str(Path(frames) / image["file_name"]))
        if frame is None:
            raise EvalError(f"{image['file_name']} could not be read")
        looked_for = [name for name in classes if name in image["labelled_classes"]]
        not_looked_for.update(set(classes) - set(looked_for))
        found = [item for item in predict(frame, image["height_m"], image["K"]) if item.class_id in looked_for]
        truths = []
        for note in by_image[image["id"]]:
            if det_schema.class_of(note) in looked_for:
                x, y, w, h = note["bbox"]
                truths.append(Detection(det_schema.class_of(note), 1.0, x + w / 2.0, y + h / 2.0, w, h))
        for name in looked_for:
            curves[name][0].append(found)
            curves[name][1].append(truths)
        sure = [item for item in found if item.score >= pipeline.MIN_SCORE]
        pairs = det_metrics.match(sure, truths)
        hit = {truth for _number, truth in pairs if truth is not None}
        for index, truth in enumerate(truths):
            objects[truth.class_id].append((image["height_m"], (truth.width * truth.height) ** 0.5, index in hit))
        false_alarms = 0
        for number, truth in pairs:
            box = sure[number]
            if truth is not None:
                right[box.class_id] += 1
                continue
            wrong[box.class_id] += 1
            false_alarms += 1
            other = {"marker": "boundary_marker", "boundary_marker": "marker"}.get(box.class_id)
            if any(item.class_id == other and det_metrics.iou(box, item) >= det_metrics.IOU for item in truths):
                mixed[f"{other}_as_{box.class_id}"] += 1
        grounds[image["background"]].append(false_alarms)
    result = {}
    for name in classes:
        seen = objects[name]
        hits, boxes = sum(hit for _height, _side, hit in seen), right[name] + wrong[name]
        result[name] = {
            "objects": len(seen), "ap50": det_metrics.average_precision(*curves[name], name), "recall": hits / len(seen) if seen else None, "precision": right[name] / boxes if boxes else None,
            "by_height": _bands(HEIGHTS_M, "m", [(height, hit) for height, _side, hit in seen if height is not None], last_closed=True), "by_size": _bands(SIZES_PX, "px", [(side, hit) for _height, side, hit in seen]),
        }  # fmt: skip
    count = sum(wrong.values())
    return {
        "images": len(images), "classes": result, "marker_mix_ups": mixed, "not_looked_for": dict(sorted(not_looked_for.items())),
        "false_positives": {"count": count, "per_frame": count / len(images) if images else None,
                            "by_background": {name: {"frames": len(each), "count": sum(each), "per_frame": sum(each) / len(each)} for name, each in sorted(grounds.items())}},
    }  # fmt: skip


# --- which model, which test ---------------------------------------------------------------------------------


def registered_file(registry: Any, model_id: str, file: Any) -> Tuple[Dict[str, Any], Optional[Dict[str, Any]], str]:
    """(the model's entry, the engine's when the file is one, the file's sha256). Refuses a file the registry does not know."""
    entry = registry_tool._model(model_registry.load(registry), model_id)
    sha = det_manifest.sha256_of(file)
    engine = next((item for item in entry["engines"] if item["sha256"] == sha), None)
    if engine is None and sha != entry["weights"]["sha256"]:
        raise EvalError(f"{Path(file).name} is not a file of {model_id}: its sha256 is neither the weights' nor an engine's")
    return entry, engine, sha


def load_model(entry: Dict[str, Any], engine: Optional[Dict[str, Any]], file: Any) -> Any:
    if engine is not None and engine["tensorrt"] != model_registry.installed_tensorrt():
        raise EvalError(f"{Path(file).name} was built for TensorRT {engine['tensorrt']} and this machine has {model_registry.installed_tensorrt()}")
    return train.ultralytics_at(entry["versions"]["ultralytics"]).YOLO(str(file), task="detect")


def held_out(manifest: Dict[str, Any], split: str, entry: Dict[str, Any], manifests: Any) -> List[str]:
    """The split's flights. Refuses them when the model was trained or stopped early on one."""
    path = Path(manifests) / f"{entry['manifest']['id']}.yaml"
    if not path.is_file() or det_manifest.sha256_of(path) != entry["manifest"]["sha256"]:
        raise EvalError(f"the manifest the model was trained on ({entry['manifest']['id']}) is not in {Path(manifests).name}/, or is another: which flights it knows cannot be told")
    own = det_manifest.load(path)
    known = {flight for part in ("train", "val") for flight in own["splits"][part]["flights"]}
    flights = manifest["splits"][split]["flights"]
    if split == "test" and known & set(flights):
        raise EvalError(f"the model was trained on {', '.join(sorted(known & set(flights)))}: this is no test of it")
    seen = {item["sha256"] for item in own["files"] if item["split"] != "test"}
    again = sum(item["sha256"] in seen for item in manifest["files"] if item["split"] == split)
    if split == "test" and again:
        raise EvalError(f"{again} of the frames are ones the model was trained on, under another name: this is no test of it")
    return flights


def evaluate(args: argparse.Namespace, model: Any = None) -> Dict[str, Any]:
    entry, engine, sha = registered_file(args.registry, args.model, args.file)
    path = Path(args.manifests) / f"{args.manifest}.yaml"
    manifest = det_manifest.load(path)
    flights = held_out(manifest, args.split, entry, args.manifests)
    if det_manifest.sha256_of(args.labels) != manifest["labels"]["sha256"]:
        raise EvalError(f"{Path(args.labels).name} is not the labels {args.manifest} was made from")
    problems = det_manifest.problems_with_files(manifest, args.images, args.split)
    if problems:
        raise EvalError(f"{len(problems)} frame(s) are not the manifest's: {'; '.join(problems[:5])}")
    master = det_schema.load(args.labels)
    images = [image for image in master["images"] if image["flight_id"] in flights]
    if not images:
        raise EvalError(f"{args.manifest} has no frame in its {args.split} split")
    mission = None
    if args.flights:
        import det_mission

        if entry["marker_classes"] == "merged":
            raise EvalError("the flight's pipeline does not split merged markers: --flights is for a model with separate marker classes")
        strangers = sorted(set(det_mission.load(args.flights)["flights"]) - set(flights))
        if strangers:
            raise EvalError(f"{', '.join(strangers)} is not a test flight of {args.manifest}" if args.split == "test" else f"{', '.join(strangers)} is not in the {args.split} split")
        for name, flight in det_mission.load(args.flights)["flights"].items():
            if not det_mission.stamps(args.flights, flight) & {image["capture_ns"] for image in images if image["flight_id"] == name}:
                raise EvalError(f"the log given for {name} holds none of the labelled frames of that flight: it is another flight's")
    model = load_model(entry, engine, args.file) if model is None else model
    classes = [name for name in det_schema.CLASSES if name in entry["classes"] or (entry["marker_classes"] == "merged" and name in MARKERS)]
    scored = score(predictor(model, entry["classes"], entry["marker_classes"], args.mode), images, master["annotations"], args.images, classes)
    if args.flights:
        mission = det_mission.evaluate(args.flights, EngineDetector(AtInputShape(model), entry["classes"], pipeline.MIN_SCORE), args.mode, args.digit_model)
    return {
        "kind": "evaluation", "model": {"id": args.model, "file": Path(args.file).name, "file_sha256": sha, "weights_sha256": entry["weights"]["sha256"], "marker_classes": entry["marker_classes"]},
        "manifest": {"id": args.manifest, "sha256": det_manifest.sha256_of(path)}, "split": args.split, "mode": args.mode, "confidence": pipeline.MIN_SCORE, "iou": det_metrics.IOU, "evaluated": train.now(),
        **scored, "mission": mission,
    }  # fmt: skip


# --- reading reports -----------------------------------------------------------------------------------------


def _number(value: Any) -> str:
    return "-" if value is None else f"{value:.3f}"


def compare(reports: Sequence[Dict[str, Any]]) -> str:
    """Reports of one test side by side, a column each."""
    if len({(report["manifest"]["sha256"], report["split"], report["images"]) for report in reports}) != 1:
        raise EvalError("the reports are not of the same test: another manifest or split")
    if len({(mission["truth_sha256"], *mission["flights"]) for mission in (report.get("mission") for report in reports) if mission}) > 1:
        raise EvalError("the reports' missions are not of the same flights and laid markers")
    rows = [["", *(f"{report['model']['id']} {report['mode']}" for report in reports)]]
    for name in det_schema.CLASSES:
        for key in ("recall", "precision", "ap50"):
            values = [report["classes"].get(name, {}).get(key) for report in reports]
            if any(value is not None for value in values):
                rows.append([f"{name} {key}", *map(_number, values)])
    rows.append(["false positives a frame", *(_number(report["false_positives"]["per_frame"]) for report in reports)])
    rows.append(["markers taken for the other kind", *(str(sum(report["marker_mix_ups"].values())) for report in reports)])
    missions = [report.get("mission") or {} for report in reports]
    if any(missions):
        rows.append(["markers seen in 3 frames", *(_number(mission.get("seen_fraction")) for mission in missions)])
        rows.append(["markers listed that are none", *(str(mission.get("false_markers", "-")) for mission in missions)])
        rows.append(["digits right after the vote", *(str((mission.get("digits") or {}).get("right", "-")) for mission in missions)])
        rows.append(["position error, median m", *(_number((mission.get("position_error_m") or {}).get("median")) for mission in missions)])
    widths = [max(len(row[column]) for row in rows) for column in range(len(rows[0]))]
    return "\n".join("  ".join(cell.ljust(width) for cell, width in zip(row, widths)).rstrip() for row in rows)


def main(argv: Optional[List[str]] = None, model: Any = None) -> int:
    parser = argparse.ArgumentParser(description="Score a model on a manifest's held-out frames (DAT-05).")
    parser.add_argument("--compare", nargs="+", metavar="REPORT", help="lay reports of one test side by side, and do nothing else")
    parser.add_argument("--model", help="the model's id in the registry")
    parser.add_argument("--file", help="its weights, or one of its engines (on the Jetson)")
    parser.add_argument("--manifest", help="the manifest whose frames it is tested on, det-<YYYY>.<n>")
    parser.add_argument("--split", choices=("test", "val"), default="test")
    parser.add_argument("--mode", choices=MODES, default="full")
    parser.add_argument("--images", help="the folder the manifest's paths start from: the full frames")
    parser.add_argument("--labels", help="the master labels the manifest was made from")
    parser.add_argument("--flights", help="logged surveys and where their markers lay (YAML, det_mission.py), for the mission's own measure")
    parser.add_argument("--digit-model", help="the digit reader's model (ONNX), for the digits after the vote; needs --flights")
    parser.add_argument("--out", help="where the report goes")
    parser.add_argument("--registry", default=str(registry_tool.REGISTRY), help=argparse.SUPPRESS)
    parser.add_argument("--manifests", default=str(det_manifest.FOLDER), help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    try:
        if args.compare:
            print(compare([json.loads(Path(path).read_text(encoding="utf-8")) for path in args.compare]))
            return 0
        lacking = [f"--{name}" for name in ("model", "file", "manifest", "images", "labels", "out") if not getattr(args, name)]
        if args.digit_model and not args.flights:
            lacking.append("--flights (for --digit-model)")
        if lacking:
            raise EvalError(f"{', '.join(lacking)} is needed")
        report = evaluate(args, model)
        Path(args.out).write_text(json.dumps(report, indent=1) + "\n", encoding="utf-8")
    except Exception as error:  # noqa: BLE001  (whatever stops it: no report, and the reason)
        print(f"eval: {type(error).__name__}: {error}", file=sys.stderr)
        return 2
    print(compare([report]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
