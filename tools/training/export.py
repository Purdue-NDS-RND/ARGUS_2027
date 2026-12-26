#!/usr/bin/env python3
"""Write a finished run's detector as ONNX, 736 x 1280 (DAT-03). Off the aircraft; needs Ultralytics, torch and onnx.

  python3 tools/training/export.py --run <the run's folder>

`weights/best.onnx` goes beside the weights, and its sha256 and input shape
into the run's `meta.json`. The file is read back: another input shape than
the engine's, or other classes than the run was trained on, is refused. The
engine is built from it on the Jetson (build_engine.sh).

Exit code 0 when written, 2 when not.
"""

from __future__ import annotations

import argparse
import ast
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

if str(Path(__file__).resolve().parent) not in sys.path:
    sys.path.insert(0, str(Path(__file__).resolve().parent))

import det_manifest  # noqa: E402
import train  # noqa: E402

INPUT_SHAPE = (736, 1280)  # height, width: argus_localisation.shrink.ENGINE_SIZE


def _value(text: str) -> Any:
    try:
        return ast.literal_eval(text)
    except (ValueError, SyntaxError):
        return text


def read_onnx(path: Any) -> Tuple[List[int], Dict[str, Any]]:
    """(the input's shape, Ultralytics' own notes in the file: stride, task, batch, imgsz, names and the rest)."""
    import onnx

    model = onnx.load(str(path))
    shape = [int(dim.dim_value) for dim in model.graph.input[0].type.tensor_type.shape.dim]
    return shape, {item.key: _value(item.value) for item in model.metadata_props}


def check_onnx(path: Any, classes: List[str]) -> Dict[str, Any]:
    """The file's notes, if it is the engine's input and the run's classes."""
    shape, notes = read_onnx(path)
    if shape != [1, 3, *INPUT_SHAPE]:
        raise train.TrainError(f"the ONNX file takes {shape}, not one picture of 736 x 1280")
    names = notes.get("names")
    named = [names.get(number) for number in range(len(names))] if isinstance(names, dict) else names
    if named != list(classes):
        raise train.TrainError(f"the ONNX file's classes are {named}, and the run was trained on {list(classes)}")
    return notes


def export(folder: Any) -> Path:
    folder = Path(folder)
    meta = train.read_run(folder)
    ultralytics = train.ultralytics_at(meta["versions"]["ultralytics"])
    settings = {**meta["export"], "imgsz": tuple(meta["export"]["imgsz"])}
    if settings["imgsz"] != INPUT_SHAPE:
        raise train.TrainError(f"the configuration exports {settings['imgsz']}, and the engine's input is 736 x 1280")
    out = Path(ultralytics.YOLO(str(folder / meta["weights"]["file"])).export(**settings))
    check_onnx(out, meta["classes"])
    meta["onnx"] = {"file": out.relative_to(folder).as_posix(), "sha256": det_manifest.sha256_of(out), "input_shape": list(INPUT_SHAPE)}
    train.write_meta(folder, meta)
    return out


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Write a finished run's detector as ONNX at 736 x 1280 (DAT-03).")
    parser.add_argument("--run", required=True, help="the run's folder, as train.py left it")
    args = parser.parse_args(argv)
    try:
        out = export(args.run)
    except Exception as error:  # noqa: BLE001  (the exporter raises what it likes)
        print(f"export: {type(error).__name__}: {error}", file=sys.stderr)
        return 2
    print(f"exported: {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
