#!/usr/bin/env python3
"""Check that the engine finds what the weights find (DAT-03). On the Jetson, where both run.

  python3 tools/training/parity.py --run <the run's folder> --engine <run id>.engine --data <training folder> --out parity.json

300 validation pictures, the same ones every time, go through the `.pt`
weights and through the engine. The engine may lose 0.01 of mAP50 and no
more. The report names both files by their sha256, and a model is not
promoted without it (DAT-05).

Exit code 0 when it passes, 1 when the engine loses more, 2 when it could
not be checked.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence

REPO = Path(__file__).resolve().parents[2]
for path in (Path(__file__).resolve().parent, *(REPO / "src" / package for package in ("argus_localisation", "drone_mission_core"))):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

import build_engine  # noqa: E402
import det_manifest  # noqa: E402
import det_metrics  # noqa: E402
import train  # noqa: E402
from argus_localisation import engine as engine_detector  # noqa: E402
from argus_localisation import shrink  # noqa: E402
from drone_mission_core.detection_contract import Detection  # noqa: E402
from export import INPUT_SHAPE  # noqa: E402

IMAGES = 300
MAX_LOSS = 0.01
CONFIDENCE = 0.001  # low, so that the whole curve of precision over recall is there


class ParityError(RuntimeError):
    """The check could not be made. The message says why."""


def pictures(data: Path) -> List[Path]:
    """The 300 validation pictures, chosen by a hash of their names."""
    found = sorted((data / "images" / "val").glob("*.png"), key=lambda path: hashlib.sha256(path.name.encode()).hexdigest())
    if len(found) < IMAGES:
        raise ParityError(f"there are {len(found)} validation pictures and the check takes {IMAGES}")
    return found[:IMAGES]


def labels(path: Path, names: Sequence[str]) -> List[Detection]:
    width, height = shrink.DETECTOR_SIZE
    made = []
    for line in path.read_text(encoding="utf-8").splitlines():
        number, cx, cy, w, h = line.split()
        made.append(Detection(names[int(number)], 1.0, float(cx) * width, float(cy) * height, float(w) * width, float(h) * height))
    return made


class AtInputShape:
    """The model asked at the engine's own input shape: weights would otherwise take the shape they were trained at."""

    def __init__(self, model: Any) -> None:
        self._model = model

    def __call__(self, image: Any, conf: float, verbose: bool) -> Any:
        return self._model(image, conf=conf, verbose=verbose, imgsz=INPUT_SHAPE)


def read(path: Path) -> Any:
    import cv2

    picture = cv2.imread(str(path))
    if picture is None:  # Ultralytics would look at pictures of its own instead
        raise ParityError(f"{path.name} could not be read")
    return picture


def compare(weights: Any, engine: Any, data: Any, names: Sequence[str]) -> Dict[str, Any]:
    """The two models' mAP50 on the same pictures. `weights` and `engine` are called as Ultralytics' models are."""
    data = Path(data)
    chosen = pictures(data)
    truths = [labels(data / "labels" / "val" / f"{path.stem}.txt", names) for path in chosen]
    scores: Dict[str, Any] = {}
    for key, model in (("weights", weights), ("engine", engine)):
        detector = engine_detector.EngineDetector(AtInputShape(model), names, CONFIDENCE)
        found = [detector.detect(read(path), 0) for path in chosen]
        scores[f"map50_{key}"] = det_metrics.mean_ap(found, truths, names)
        scores[f"ap50_{key}"] = {name: det_metrics.average_precision(found, truths, name) for name in names}
    if scores["map50_weights"] is None:
        raise ParityError("the validation pictures hold no labelled object")
    if scores["map50_weights"] <= 0.0:
        raise ParityError("the weights find nothing in the validation pictures: an engine that finds nothing either would pass")
    loss = scores["map50_weights"] - scores["map50_engine"]
    return {"images": len(chosen), **scores, "loss": loss, "max_loss": MAX_LOSS, "passed": bool(loss <= MAX_LOSS + 1e-9)}


def check(folder: Any, engine: Any, data: Any) -> Dict[str, Any]:
    folder, engine, data = Path(folder), Path(engine), Path(data)
    meta = train.read_run(folder)
    if meta.get("smoke"):
        raise ParityError(f"{meta['run_id']} is a smoke run: not a model to check")
    here = build_engine.machine()
    try:
        record = json.loads(engine.with_name(engine.name + ".json").read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        raise ParityError(f"{engine.name} has no record beside it ({engine.name}.json, written by build_engine)") from error
    if record.get("sha256") != det_manifest.sha256_of(engine) or record.get("run") != meta["run_id"]:
        raise ParityError(f"{engine.name} is not the engine its record is about, or not this run's")
    if not meta.get("onnx") or record.get("onnx_sha256") != meta["onnx"]["sha256"]:
        raise ParityError(f"{engine.name} was built from another ONNX file than the run's: the run was exported again since")
    if record.get("tensorrt") != here["tensorrt"]:
        raise ParityError(f"{engine.name} was built for TensorRT {record.get('tensorrt')} and this machine has {here['tensorrt']}")
    if not (data / "manifest.yaml").is_file() or det_manifest.sha256_of(data / "manifest.yaml") != meta["manifest"]["sha256"]:
        raise ParityError(f"{data.name} is not the dataset the run was trained on ({meta['manifest']['id']})")
    problems = det_manifest.problems_with_folder(det_manifest.load(data / "manifest.yaml"), data)
    if problems:
        raise ParityError(f"{data.name} is not as the manifest's build left it: {'; '.join(problems)}")
    ultralytics = train.ultralytics_at(meta["versions"]["ultralytics"])
    result = compare(ultralytics.YOLO(str(folder / meta["weights"]["file"])), ultralytics.YOLO(str(engine), task="detect"), data, meta["classes"])
    return {"kind": "parity", "run": meta["run_id"], "manifest": meta["manifest"], "weights_sha256": meta["weights"]["sha256"], "engine_sha256": record["sha256"], "tensorrt": here["tensorrt"], "device": here["device"], **result}


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Check that the engine finds what the weights find (DAT-03).")
    parser.add_argument("--run", required=True, help="the run's folder")
    parser.add_argument("--engine", required=True, help="the engine build_engine.sh made of it, with its .json beside it")
    parser.add_argument("--data", required=True, help="the training folder the run was trained on")
    parser.add_argument("--out", required=True, help="where the report goes")
    args = parser.parse_args(argv)
    try:
        report = check(args.run, args.engine, args.data)
    except Exception as error:  # noqa: BLE001
        print(f"parity: {type(error).__name__}: {error}", file=sys.stderr)
        return 2
    Path(args.out).write_text(json.dumps(report, indent=1) + "\n", encoding="utf-8")
    print(f"{'PASS' if report['passed'] else 'FAIL'}: the engine loses {report['loss']:.4f} of mAP50 on {report['images']} pictures (at most {MAX_LOSS})")
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
