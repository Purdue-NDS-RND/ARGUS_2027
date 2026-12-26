#!/usr/bin/env python3
"""Enter models and engines in the model registry, from the records their runs left (DAT-04). No ROS.

  python3 tools/training/registry.py add        --id det-y26n-1 --run <run's folder> --drive-folder training/runs
  python3 tools/training/registry.py add-engine --id det-y26n-1 --record <run id>.engine.json
  python3 tools/training/registry.py retire     --id det-y26n-1
  python3 tools/training/registry.py show       [--id det-y26n-1]
  python3 tools/training/registry.py check
  python3 tools/training/registry.py flight-check --id det-y26n-1 --engine-dir <the engines' folder>      (on the Jetson, before go)

`add` reads the run's meta.json (train.py, export.py) and enters a
candidate. `add-engine` reads the record build_engine.sh wrote beside the
engine. `flight-check` is the aircraft's own check of a model id, made on
the ground, and it prints the `--engine` and `--engine-sha256` tools/go.py
takes: a node that refuses its engine only says so in its log, and the
mission does not wait for it. A model is promoted by promote.py alone, on its
evaluation (DAT-05).

The registry is tools/training/registry.yaml; commit it after a change.
Exit code 0 when done, 2 when refused.
"""

from __future__ import annotations

import argparse
import copy
import json
import os
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional

REPO = Path(__file__).resolve().parents[2]
for folder in (REPO / "src" / package for package in ("argus_localisation", "drone_mission_core")):
    if str(folder) not in sys.path:
        sys.path.insert(0, str(folder))

from argus_localisation import model_registry  # noqa: E402
from argus_localisation.model_registry import RegistryError, sha256_of  # noqa: E402

REGISTRY = Path(__file__).resolve().parent / "registry.yaml"
HEADER = """\
# The model registry (DAT-04): every trained model, what it was made from, its engines and its status. Metadata only: weights,
# ONNX files and engines are on the team Drive and on the Jetsons. Edited with tools/training/registry.py, not by hand;
# promoted only by tools/training/promote.py. The aircraft reads it when the node flag features.model_registry is on.
"""


def save(registry: Dict[str, Any], path: Any) -> None:
    """Writes the registry whole, or not at all if it breaks a rule."""
    import yaml

    found = model_registry.problems(registry)
    if found:
        raise RegistryError("; ".join(found))
    path = Path(path)
    new = path.with_name(path.name + ".new")
    new.write_text(HEADER + yaml.safe_dump(registry, sort_keys=False, width=200), encoding="utf-8")
    os.replace(new, path)


def _record(path: Path) -> Dict[str, Any]:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        raise RegistryError(f"{path.name} could not be read ({error})") from error


def add(registry: Dict[str, Any], model_id: str, run: Any, drive_folder: str) -> None:
    run = Path(run)
    if model_id in registry["models"]:
        raise RegistryError(f"{model_id} is in the registry already: another run is another model")
    if any(mark in drive_folder for mark in ("://", "?")) or not drive_folder.strip():
        raise RegistryError("--drive-folder is the runs' folder on the team Drive, a path and not an address")
    meta = _record(run / "meta.json")
    if meta.get("status") != "finished":
        raise RegistryError(f"the run {run.name} is {meta.get('status')}, not finished")
    if meta.get("smoke"):
        raise RegistryError(f"{run.name} is a smoke run: not a model to use")
    if not meta.get("onnx"):
        raise RegistryError(f"{run.name} has no ONNX file on record: export it first (export.py)")
    for part in ("weights", "onnx"):
        if sha256_of(run / meta[part]["file"]) != meta[part]["sha256"]:
            raise RegistryError(f"{meta[part]['file']} has another sha256 than the run's record")
    place = f"{drive_folder.strip('/')}/{meta['run_id']}"
    registry["models"][model_id] = {
        "task": "detect", "status": "candidate", "classes": list(meta["classes"]), "marker_classes": meta["marker_classes"], "manifest": dict(meta["manifest"]),
        "run": {"id": meta["run_id"], "git_sha": meta["git_sha"], "config_sha256": meta["config"]["sha256"]}, "versions": dict(meta["versions"]),
        "weights": {"location": f"{place}/{meta['weights']['file']}", "sha256": meta["weights"]["sha256"]}, "onnx": {"location": f"{place}/{meta['onnx']['file']}", "sha256": meta["onnx"]["sha256"]},
        "input_shape": list(meta["onnx"]["input_shape"]), "engines": [], "evaluation": None,
    }  # fmt: skip


def _model(registry: Dict[str, Any], model_id: str) -> Dict[str, Any]:
    if model_id not in registry["models"]:
        raise RegistryError(f"{model_id} is not in the registry")
    return registry["models"][model_id]


def add_engine(registry: Dict[str, Any], model_id: str, record: Any) -> None:
    entry, engine = _model(registry, model_id), _record(Path(record))
    if any(engine.get("sha256") == known["sha256"] for known in entry["engines"]):
        raise RegistryError(f"{engine.get('file')} is registered already")
    entry["engines"].append({key: engine.get(key) for key in model_registry.ENGINE_KEYS})


def show(registry: Dict[str, Any], model_id: Optional[str]) -> str:
    lines = []
    for name, entry in registry["models"].items():
        if model_id in (None, name):
            lines.append(f"{name}: {entry['status']}, {entry['task']}, classes {', '.join(entry['classes'])}, manifest {entry['manifest']['id']}, run {entry['run']['id']}")
            lines += [f"  {engine['file']}: TensorRT {engine['tensorrt']}, {engine['device']}, {engine['power_mode']}\n    --engine-sha256 {engine['sha256']}" for engine in entry["engines"]]
            lines.append(f"  evaluation: {entry['evaluation']['report'] if entry['evaluation'] else 'none'}")
    return "\n".join(lines) or "no model is registered"


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Enter models and engines in the model registry (DAT-04).")
    parser.add_argument("--registry", default=str(REGISTRY), help=argparse.SUPPRESS)
    commands = parser.add_subparsers(dest="command", required=True)
    one = commands.add_parser("add", help="enter a finished, exported run as a candidate")
    one.add_argument("--id", required=True)
    one.add_argument("--run", required=True)
    one.add_argument("--drive-folder", required=True, help="the folder on the team Drive the run's folder is in")
    two = commands.add_parser("add-engine", help="enter an engine built of a registered model")
    two.add_argument("--id", required=True)
    two.add_argument("--record", required=True, help="the .engine.json build_engine.sh wrote")
    commands.add_parser("retire", help="take a model out of use").add_argument("--id", required=True)
    commands.add_parser("show", help="what is registered").add_argument("--id")
    commands.add_parser("check", help="whether the registry is whole")
    three = commands.add_parser("flight-check", help="on the Jetson: whether the node would start with this model, and its engine for tools/go.py")
    three.add_argument("--id", required=True)
    three.add_argument("--engine-dir", required=True, help="the node's engine_dir")
    args = parser.parse_args(argv)
    try:
        registry = copy.deepcopy(model_registry.load(args.registry))
        if args.command == "show":
            if args.id:
                _model(registry, args.id)
            print(show(registry, args.id))
            return 0
        if args.command == "check":
            print(f"whole: {len(registry['models'])} model(s)")
            return 0
        if args.command == "flight-check":
            found = model_registry.flight_engine(args.registry, args.id, args.engine_dir, model_registry.installed_tensorrt())
            print(f"{found.model_id} ({found.status}{'' if found.promoted else ', and not promoted on this engine'}) may start here. For tools/go.py:\n  --engine {found.path} --engine-sha256 {found.sha256}")
            return 0
        if args.command == "add":
            add(registry, args.id, args.run, args.drive_folder)
        elif args.command == "add-engine":
            add_engine(registry, args.id, args.record)
        else:
            _model(registry, args.id)["status"] = "retired"
        save(registry, args.registry)
    except (RegistryError, KeyError, OSError) as error:
        print(f"registry: {error}", file=sys.stderr)
        return 2
    print(f"{args.id}: done. Commit {Path(args.registry).name}.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
