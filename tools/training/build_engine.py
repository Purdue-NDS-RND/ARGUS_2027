#!/usr/bin/env python3
"""Build a run's FP16 TensorRT engine from its ONNX file (DAT-03). On the Jetson only; started by build_engine.sh.

  python3 tools/training/build_engine.py --run <the run's folder> --out <folder for engines>

It writes `<run id>.engine` and `<run id>.engine.json`: the engine's sha256,
the ONNX file it came from, the device, JetPack, TensorRT and power mode. The
model registry (DAT-04) takes that record in, and the aircraft refuses an
engine that does not match it.

The engine is built by Ultralytics' own `onnx2engine`, which puts the
model's notes (input size, classes) in front of it; the 2026-style loader
reads them there. Nothing here installs anything.

Exit code 0 when built, 2 when not.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional

if str(Path(__file__).resolve().parent) not in sys.path:
    sys.path.insert(0, str(Path(__file__).resolve().parent))

import build_dataset  # noqa: E402
import det_manifest  # noqa: E402
import export  # noqa: E402
import train  # noqa: E402

ROOT = Path("/")
NOTES = ("stride", "task", "batch", "imgsz", "names")  # what the loader reads from an engine's notes


def ask(*command: str) -> str:
    """What a command prints, or "" when it is not there or fails."""
    try:
        return subprocess.run(command, capture_output=True, text=True, timeout=20, check=True).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return ""


def power_mode() -> str:
    """The Jetson's power mode by name, or "unknown"."""
    for line in ask("nvpmodel", "-q").splitlines():
        if "Power Mode" in line and ":" in line:
            return line.split(":", 1)[1].strip() or "unknown"
    return "unknown"


def machine() -> Dict[str, str]:
    """The device, JetPack, TensorRT and power mode. Refuses a machine that is no Jetson or has no TensorRT."""
    release = ROOT / "etc" / "nv_tegra_release"
    if not release.is_file():
        raise train.TrainError("this is not a Jetson: the engine is built where it runs")
    model = ROOT / "proc" / "device-tree" / "model"
    device = model.read_bytes().rstrip(b"\0").decode("utf-8", "replace").strip() if model.is_file() else ""
    try:
        import tensorrt
    except ImportError as error:
        raise train.TrainError("TensorRT's Python module is not installed here: it comes with JetPack") from error
    jetpack = ask("dpkg-query", "-W", "-f", "${Version}", "nvidia-jetpack") or release.read_text(encoding="utf-8", errors="replace").splitlines()[0].lstrip("# ").strip()
    return {"device": device or "unknown", "jetpack": jetpack, "tensorrt": str(tensorrt.__version__), "power_mode": power_mode()}


def build(folder: Any, out: Any) -> Path:
    folder, out = Path(folder), build_dataset.outside_the_repo(out)
    here = machine()
    meta = json.loads((folder / train.META).read_text(encoding="utf-8"))
    if not meta.get("onnx"):
        raise train.TrainError(f"the run {folder.name} has no ONNX file on record: export it first (export.py)")
    onnx_file = folder / meta["onnx"]["file"]
    if det_manifest.sha256_of(onnx_file) != meta["onnx"]["sha256"]:
        raise train.TrainError(f"{onnx_file.name} has another sha256 than the run's record")
    train.ultralytics_at(meta["versions"]["ultralytics"])
    notes = export.check_onnx(onnx_file, meta["classes"])
    missing = [key for key in NOTES if key not in notes]
    if missing:
        raise train.TrainError(f"the ONNX file has no {', '.join(missing)} in its notes: the loader needs them in the engine")
    from ultralytics.utils.export.engine import onnx2engine

    out.mkdir(parents=True, exist_ok=True)
    engine = out / f"{meta['run_id']}.engine"
    if engine.exists():
        raise train.TrainError(f"{engine.name} is there already: an engine is not built over another")
    onnx2engine(str(onnx_file), str(engine), half=True, int8=False, dynamic=False, shape=(1, 3, *export.INPUT_SHAPE), metadata=notes)
    record = {"file": engine.name, "sha256": det_manifest.sha256_of(engine), "onnx_sha256": meta["onnx"]["sha256"], "run": meta["run_id"], "input_shape": list(export.INPUT_SHAPE), "precision": "fp16", **here}
    engine.with_name(engine.name + ".json").write_text(json.dumps(record, indent=1) + "\n", encoding="utf-8")
    return engine


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Build a run's FP16 TensorRT engine, on the Jetson (DAT-03).")
    parser.add_argument("--run", required=True, help="the run's folder: meta.json and the ONNX file")
    parser.add_argument("--out", required=True, help="the folder engines are kept in on this Jetson, outside the repo")
    args = parser.parse_args(argv)
    try:
        engine = build(args.run, args.out)
    except Exception as error:  # noqa: BLE001  (TensorRT raises what it likes)
        print(f"build_engine: {type(error).__name__}: {error}", file=sys.stderr)
        return 2
    print(f"built: {engine}")
    print(f"next, here: python3 tools/training/parity.py --run {args.run} --engine {engine} --data <training folder> --out parity.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
