"""The model registry as the aircraft reads it (DAT-04). No ROS.

`tools/training/registry.yaml` says of every trained model what it was made
from, which engines were built of it and for what, and whether it is a
`candidate`, `promoted` or `retired`. With the node flag
`features.model_registry` on, the detector is named by its model id and
`flight_engine` finds its engine: the one built for the TensorRT installed
here, in the folder this aircraft keeps its engines in, with the sha256 it
was registered with. Anything that does not match is a RegistryError before
an engine is loaded: the node does not start, and says so in its log. The
mission does not wait for the node, so `tools/training/registry.py
flight-check` makes the same check on the ground, before `go`.

The registry holds metadata only. tools/training/registry.py edits it, with
the checks below; only tools/training/promote.py promotes (DAT-05).
"""

from __future__ import annotations

import hashlib
import re
from dataclasses import dataclass
from pathlib import Path, PurePosixPath
from typing import Any, Dict, List, Tuple

from drone_mission_core import detection_contract as contract

SCHEMA_VERSION = 1
TASKS = ("detect", "digit")
STATUSES = ("candidate", "promoted", "retired")
INPUT_SHAPE = [736, 1280]  # height, width: shrink.ENGINE_SIZE
MODEL_ID = re.compile(r"[a-z0-9][a-z0-9._-]*")
SHA256 = re.compile(r"[0-9a-f]{64}")
MODEL_KEYS = ("task", "status", "classes", "marker_classes", "manifest", "run", "versions", "weights", "onnx", "input_shape", "engines", "evaluation")
ENGINE_KEYS = ("file", "sha256", "onnx_sha256", "run", "input_shape", "precision", "device", "jetpack", "tensorrt", "power_mode")


class RegistryError(RuntimeError):
    """The registry is not whole, or the model it names cannot fly here. The message says why."""


@dataclass(frozen=True)
class FlightEngine:
    model_id: str
    path: Path
    classes: Tuple[str, ...]  # what each of the engine's class numbers is on the detection contract
    status: str  # the model's
    sha256: str
    promoted: bool  # whether this engine is the one the model was promoted on: another of its engines has been tested by nobody


def sha256_of(path: Any) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as file:
        for block in iter(lambda: file.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def installed_tensorrt() -> str:
    try:
        import tensorrt
    except ImportError as error:
        raise RegistryError(f"TensorRT is not installed here ({error}): a registered engine is checked against its version") from error
    return str(tensorrt.__version__)


def _plain_path(value: Any) -> bool:
    return isinstance(value, str) and bool(value.strip()) and not any(mark in value for mark in ("://", "?", "\\")) and not value.startswith(("/", "~")) and ".." not in PurePosixPath(value).parts


def _hash(value: Any) -> bool:
    return isinstance(value, str) and SHA256.fullmatch(value) is not None


def _entry_problems(entry: Any) -> List[str]:
    if not isinstance(entry, dict):
        return ["is not a mapping"]
    missing = [key for key in MODEL_KEYS if key not in entry]
    if missing:
        return [f"has no {', '.join(missing)}"]
    found = []
    if entry["task"] not in TASKS:
        found.append(f"task {entry['task']!r} is not one of {', '.join(TASKS)}")
    if entry["status"] not in STATUSES:
        found.append(f"status {entry['status']!r} is not one of {', '.join(STATUSES)}")
    classes = entry["classes"]
    if not isinstance(classes, list) or not classes or (entry["task"] == "detect" and any(name not in contract.CLASSES for name in classes)):
        found.append(f"classes {classes!r} are not all on the detection contract")
    if entry["marker_classes"] not in ("separate", "merged"):
        found.append(f"marker_classes {entry['marker_classes']!r} is not separate or merged")
    for part, keys in (("manifest", ("id", "sha256")), ("run", ("id", "git_sha", "config_sha256")), ("weights", ("location", "sha256")), ("onnx", ("location", "sha256"))):
        value = entry[part]
        lacking = [key for key in keys if not (isinstance(value, dict) and value.get(key))]
        if lacking:
            found.append(f"{part} has no {', '.join(lacking)}")
            continue
        if "sha256" in keys and not _hash(value["sha256"]):
            found.append(f"{part} has no whole sha256")
        if "location" in keys and not _plain_path(value["location"]):
            found.append(f"{part}'s location is not a path on the team Drive")
    if entry["status"] == "promoted" and not (isinstance(entry["evaluation"], dict) and entry["evaluation"].get("report") and _hash(entry["evaluation"].get("sha256"))):
        found.append("is promoted with no evaluation on record")
    elif entry["status"] == "promoted" and entry["evaluation"].get("engine_sha256") not in [engine.get("sha256") for engine in (entry["engines"] if isinstance(entry["engines"], list) else []) if isinstance(engine, dict)]:
        found.append("is promoted on an evaluation that names none of its engines")
    if not isinstance(entry["engines"], list):
        return found + ["engines is not a list"]
    for engine in entry["engines"]:
        lacking = [key for key in ENGINE_KEYS if not (isinstance(engine, dict) and engine.get(key))]
        if lacking:
            found.append(f"an engine has no {', '.join(lacking)}")
            continue
        if not _plain_path(engine["file"]) or "/" in engine["file"]:
            found.append(f"engine file {engine['file']!r} is not a file's name")
        if not _hash(engine["sha256"]):
            found.append(f"engine {engine['file']} has no whole sha256")
        if isinstance(entry["onnx"], dict) and engine["onnx_sha256"] != entry["onnx"].get("sha256"):
            found.append(f"engine {engine['file']} was built from another ONNX file than the model's")
    return found


def problems(registry: Any) -> List[str]:
    if not isinstance(registry, dict) or registry.get("schema") != SCHEMA_VERSION or not isinstance(registry.get("models"), dict):
        return [f"it is not a registry of schema {SCHEMA_VERSION} with its 'models'"]
    found = []
    for name, entry in registry["models"].items():
        if not isinstance(name, str) or not MODEL_ID.fullmatch(name):
            found.append(f"model id {name!r} is not lower case letters, digits, dots, dashes and underscores")
        found += [f"{name} {problem}" for problem in _entry_problems(entry)]
    for task in TASKS:
        promoted = sorted(str(name) for name, entry in registry["models"].items() if isinstance(entry, dict) and entry.get("task") == task and entry.get("status") == "promoted")
        if len(promoted) > 1:
            found.append(f"{', '.join(promoted)} are all promoted for the task {task}: one is")
    return found


def load(path: Any) -> Dict[str, Any]:
    import yaml

    try:
        registry = yaml.safe_load(Path(str(path)).expanduser().read_text(encoding="utf-8"))
    except (OSError, ValueError, yaml.YAMLError) as error:
        raise RegistryError(f"the model registry at '{path}' could not be read ({error})") from error
    found = problems(registry)
    if found:
        raise RegistryError(f"the model registry is not whole: {'; '.join(found)}")
    return registry


def flight_engine(registry_path: Any, model_id: str, engine_dir: Any, tensorrt: str) -> FlightEngine:
    """The engine of a registered detector that may run here. Raises RegistryError with the reason when none may."""
    for name, value in (("model_registry_path", registry_path), ("model_id", model_id), ("engine_dir", engine_dir)):
        if not str(value).strip():
            raise RegistryError(f"features.model_registry needs {name}, which is empty")
    models = load(registry_path)["models"]
    if model_id not in models:
        raise RegistryError(f"model '{model_id}' is not in the registry, which has {', '.join(sorted(models)) or 'none'}")
    entry = models[model_id]
    if entry["task"] != "detect":
        raise RegistryError(f"model '{model_id}' is for the task {entry['task']}, not a detector")
    if entry["status"] == "retired":
        raise RegistryError(f"model '{model_id}' is retired")
    if entry["marker_classes"] != "separate":
        raise RegistryError(f"model '{model_id}' was trained with the two marker classes merged, and nothing in flight tells them apart again")
    if not entry["engines"]:
        raise RegistryError(f"model '{model_id}' has no engine: build it on this Jetson (tools/training/build_engine.sh) and register it")
    fitting = [engine for engine in entry["engines"] if engine["tensorrt"] == tensorrt]
    if not fitting:
        raise RegistryError(f"model '{model_id}' has engines for TensorRT {', '.join(sorted({engine['tensorrt'] for engine in entry['engines']}))} and this machine has {tensorrt}")
    folder = Path(str(engine_dir)).expanduser()
    there = [engine for engine in fitting if (folder / engine["file"]).is_file()]
    if not there:
        raise RegistryError(f"{', '.join(engine['file'] for engine in fitting)} is not in {folder}")
    for engine in there:
        found = sha256_of(folder / engine["file"])
        if found != engine["sha256"]:
            continue
        if entry["input_shape"] != INPUT_SHAPE or engine["input_shape"] != INPUT_SHAPE:
            raise RegistryError(f"{engine['file']} takes {engine['input_shape']}, and the detector's input is 736 x 1280")
        if engine["precision"] != "fp16":
            raise RegistryError(f"{engine['file']} is {engine['precision']}, and only fp16 engines fly")
        promoted = entry["status"] == "promoted" and entry["evaluation"]["engine_sha256"] == engine["sha256"]
        return FlightEngine(model_id, folder / engine["file"], tuple(entry["classes"]), entry["status"], engine["sha256"], promoted)
    raise RegistryError(f"{there[0]['file']} in {folder} has another sha256 than the registry's: it is not the engine that was registered")
