#!/usr/bin/env python3
"""Time a registered engine on the Jetson, on real frames (DAT-05). No ROS.

  python3 tools/training/latency.py --model det-y26n-1 --file <run id>.engine --images <a folder of full frames> --out latency.json

`detect_ms` is the flight's own detect call: the engine with what
Ultralytics does before and after it. Shrinking the frame is timed beside
it, not in it. The power mode the Jetson is in goes in the report: set the
one that will be flown first (`nvpmodel -q` says which it is).

Exit code 0 when timed, 2 when not. The 50 ms line is promote.py's.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional

if str(Path(__file__).resolve().parent) not in sys.path:
    sys.path.insert(0, str(Path(__file__).resolve().parent))

import build_engine  # noqa: E402
import eval as evaluation  # noqa: A004, E402  (tools/training/eval.py)
import registry as registry_tool  # noqa: E402
import train  # noqa: E402
from argus_localisation import pipeline, shrink  # noqa: E402
from argus_localisation.engine import EngineDetector  # noqa: E402

FRAMES = 300
WARM_UP = 20  # the first frames of an engine are slow and are not flown on
IN_MEMORY = 8  # different frames, taken in turn


def measure(detector: Any, frames: List[Any], clock: Callable[[], float]) -> Dict[str, Any]:
    import numpy as np

    shrinks, detects = [], []
    for number in range(WARM_UP + FRAMES):
        started = clock()
        small = shrink.shrink_for_detector(frames[number % len(frames)])
        shrunk = clock()
        detector.detect(small, 0)
        done = clock()
        if number >= WARM_UP:
            shrinks.append(1000.0 * (shrunk - started))
            detects.append(1000.0 * (done - shrunk))
    return {"frames": FRAMES, **{name: {"p50": float(np.percentile(values, 50)), "p95": float(np.percentile(values, 95))} for name, values in (("detect_ms", detects), ("shrink_ms", shrinks))}}


def time_engine(args: argparse.Namespace, model: Any, clock: Callable[[], float]) -> Dict[str, Any]:
    import cv2

    entry, engine, sha = evaluation.registered_file(args.registry, args.model, args.file)
    if engine is None:
        raise evaluation.EvalError(f"{Path(args.file).name} is the model's weights: an engine is timed")
    here = build_engine.machine()
    if here["tensorrt"] != engine["tensorrt"]:
        raise evaluation.EvalError(f"{engine['file']} was built for TensorRT {engine['tensorrt']} and this machine has {here['tensorrt']}")
    paths = sorted(path for path in Path(args.images).rglob("*") if path.suffix.lower() in (".jpg", ".jpeg", ".png"))[:IN_MEMORY]
    frames = [frame for frame in (cv2.imread(str(path)) for path in paths) if frame is not None and (frame.shape[1], frame.shape[0]) == (3840, 2160)]
    if not frames:
        raise evaluation.EvalError(f"no full 3840 x 2160 frame is in {Path(args.images).name}")
    model = evaluation.load_model(entry, engine, args.file) if model is None else model
    timed = measure(EngineDetector(evaluation.AtInputShape(model), entry["classes"], pipeline.MIN_SCORE), frames, clock)
    return {"kind": "latency", "model": args.model, "engine": engine["file"], "engine_sha256": sha, "input_shape": engine["input_shape"], "precision": engine["precision"], **here, "timed": train.now(), **timed}


def main(argv: Optional[List[str]] = None, model: Any = None, clock: Callable[[], float] = time.perf_counter) -> int:
    parser = argparse.ArgumentParser(description="Time a registered engine on the Jetson (DAT-05).")
    parser.add_argument("--model", required=True, help="the model's id in the registry")
    parser.add_argument("--file", required=True, help="its engine")
    parser.add_argument("--images", required=True, help="a folder with full 3840 x 2160 frames")
    parser.add_argument("--out", required=True, help="where the report goes")
    parser.add_argument("--registry", default=str(registry_tool.REGISTRY), help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    try:
        report = time_engine(args, model, clock)
        Path(args.out).write_text(json.dumps(report, indent=1) + "\n", encoding="utf-8")
    except Exception as error:  # noqa: BLE001
        print(f"latency: {type(error).__name__}: {error}", file=sys.stderr)
        return 2
    print(f"{report['engine']}: detect p50 {report['detect_ms']['p50']:.1f} ms, p95 {report['detect_ms']['p95']:.1f} ms over {report['frames']} frames, power mode {report['power_mode']} (shrink p95 {report['shrink_ms']['p95']:.1f} ms)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
