#!/usr/bin/env python3
"""Train the detector from a configuration and a manifest (DAT-03). Off the aircraft; needs a GPU, Ultralytics and torch.

  python3 tools/training/train.py --config tools/training/configs/det_y26n_1280.yaml --data <training folder> --runs <Drive folder> [--smoke] [--ablation NAME]

`--data` and `--runs` may be the environment's ARGUS_TRAINING_DATA and
ARGUS_TRAINING_RUNS instead. The training folder is what build_dataset.py
wrote; the runs' folder is on the team Drive.

Before anything is trained it refuses:
  - a tree with anything in it that is not committed: the record names a
    commit, and the commit must be what ran; a configuration that is not in
    the commit is refused for the same reason;
  - an Ultralytics other than the configuration's;
  - a training folder that is not the one the manifest was written for;
  - a runs' folder inside the repo, and a whole run with no GPU.

Every run is a folder `<runs>/<name>-<UTC>-<commit>` with Ultralytics' own
output and `meta.json`: the commit, the hashes of the configuration and the
manifest, the versions, the GPU, the settings as given, and at the end the
results and the weights' sha256. It is written when the run starts, so a run
that was cut off is there as `started`, and one that fell over as `failed`.

`--smoke` is one epoch on a little of the data, with or without a GPU: it
shows that everything is in place. Its model is not a candidate.

Exit code 0 when trained, 2 when refused or failed.
"""

from __future__ import annotations

import argparse
import json
import os
import platform
import re
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

REPO = Path(__file__).resolve().parents[2]
if str(Path(__file__).resolve().parent) not in sys.path:
    sys.path.insert(0, str(Path(__file__).resolve().parent))

import build_dataset  # noqa: E402
import det_manifest  # noqa: E402

KEYS = ("name", "weights", "ultralytics", "manifest", "train", "export", "ablations")
TRAIN_KEYS = ("imgsz", "epochs", "patience", "batch", "seed", "deterministic", "degrees", "fliplr", "flipud", "scale", "optimizer", "mosaic")
EXPORT_KEYS = ("format", "imgsz", "half", "dynamic", "batch")
SMOKE = {"epochs": 1, "batch": 2, "workers": 0, "fraction": 0.05, "imgsz": 320}
META = "meta.json"


class TrainError(RuntimeError):
    """The run is refused, or failed. The message says why."""


def load_config(path: Any) -> Dict[str, Any]:
    import yaml

    try:
        config = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as error:
        raise TrainError(f"the configuration could not be read ({error})") from error
    for name, section, keys in (("the configuration", config, KEYS), ("train", (config or {}).get("train"), TRAIN_KEYS), ("export", (config or {}).get("export"), EXPORT_KEYS)):
        if not isinstance(section, dict) or set(section) != set(keys):
            wrong = sorted(set(section or {}) ^ set(keys))
            raise TrainError(f"{name} must have exactly {', '.join(keys)}; look at {', '.join(map(str, wrong))}")
    if not re.fullmatch(r"[\w.-]+\.pt", str(config["weights"])):
        raise TrainError(f"weights is the name of a .pt file, not {config['weights']!r}")
    for name, changes in config["ablations"].items():
        if not isinstance(changes, dict) or not changes or not set(changes) <= set(TRAIN_KEYS):
            raise TrainError(f"ablation {name} must change settings of 'train', got {changes!r}")
    return config


def git_state(repo: Any = REPO) -> Tuple[str, List[str]]:
    """(the commit, what is changed or new beside it)."""

    def git(*words: str) -> str:
        return subprocess.run(["git", "-C", str(repo), *words], check=True, capture_output=True, text=True).stdout

    try:
        return git("rev-parse", "HEAD").strip(), [line for line in git("status", "--porcelain").splitlines() if line.strip()]
    except (OSError, subprocess.CalledProcessError) as error:
        raise TrainError("git could not say which commit this is: train from a clone of the repo, at a commit") from error


def is_committed(path: Any, repo: Any = REPO) -> bool:
    """Whether a file is one of the repo's own (with git_state's clean tree: as it is in the commit)."""
    known = subprocess.run(["git", "-C", str(repo), "ls-files", "--error-unmatch", "--", str(Path(path).resolve())], capture_output=True)
    return known.returncode == 0


def ultralytics_at(version: str) -> Any:
    """The Ultralytics module, if it is the pinned one."""
    try:
        import ultralytics
    except ImportError as error:
        raise TrainError(f"Ultralytics is not installed here: this runs where ultralytics=={version} is (Colab, or a virtual environment)") from error
    if ultralytics.__version__ != version:
        raise TrainError(f"Ultralytics is {ultralytics.__version__} here and the configuration pins {version}: the two train and export differently")
    return ultralytics


def versions(ultralytics: Any) -> Dict[str, Optional[str]]:
    import cv2
    import numpy
    import torch

    return {"python": platform.python_version(), "ultralytics": ultralytics.__version__, "torch": str(torch.__version__), "cuda": torch.version.cuda, "numpy": numpy.__version__, "opencv": cv2.__version__}


def now() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def write_meta(folder: Path, meta: Dict[str, Any]) -> None:
    whole = folder / (META + ".new")
    whole.write_text(json.dumps(meta, indent=1) + "\n", encoding="utf-8")
    os.replace(whole, folder / META)


def read_run(folder: Any) -> Dict[str, Any]:
    """A finished run's record, its weights checked against it."""
    folder = Path(folder)
    try:
        meta = json.loads((folder / META).read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        raise TrainError(f"{folder.name} has no {META} that can be read: it is not a training run") from error
    if meta.get("status") != "finished":
        raise TrainError(f"the run {folder.name} is {meta.get('status')}, not finished")
    if det_manifest.sha256_of(folder / meta["weights"]["file"]) != meta["weights"]["sha256"]:
        raise TrainError(f"{meta['weights']['file']} has another sha256 than the run's record")
    return meta


def _plain(value: Any) -> Any:
    try:
        return float(value)
    except (TypeError, ValueError):
        return str(value)


def train(config_path: Any, data: Any, runs: Any, smoke: bool = False, ablation: Optional[str] = None, manifests: Any = det_manifest.FOLDER) -> Path:
    """Trains, and returns the run's folder."""
    config = load_config(config_path)
    if ablation is not None and ablation not in config["ablations"]:
        raise TrainError(f"there is no ablation {ablation!r}: the configuration has {', '.join(config['ablations'])}")
    sha, changed = git_state()
    if changed:
        raise TrainError(f"{len(changed)} file(s) are not committed ({', '.join(line[3:] for line in changed[:5])}): the run's record would name a commit that is not what ran")
    if not is_committed(config_path):
        raise TrainError(f"{Path(config_path).name} is not a committed file of this repo: the run's record names a commit, and the configuration must be in it")
    data, manifest_path = Path(data).expanduser().resolve(), Path(manifests) / f"{config['manifest']}.yaml"
    manifest = det_manifest.load(manifest_path)
    if not (data / "manifest.yaml").is_file() or det_manifest.sha256_of(data / "manifest.yaml") != det_manifest.sha256_of(manifest_path):
        raise TrainError(f"{data.name} was built for another manifest than {config['manifest']}")
    problems = det_manifest.problems_with_folder(manifest, data)
    if problems:
        raise TrainError(f"{data.name} is not as the manifest's build left it: {'; '.join(problems)}")
    runs = build_dataset.outside_the_repo(runs)
    ultralytics = ultralytics_at(config["ultralytics"])
    import torch

    gpu = torch.cuda.get_device_name(0) if torch.cuda.is_available() else None
    if gpu is None and not smoke:
        raise TrainError("there is no GPU here: a whole run needs one (--smoke does not)")

    settings = {**config["train"], **(config["ablations"][ablation] if ablation else {}), **(SMOKE if smoke else {})}
    run_id = "-".join(part for part in (config["name"], ablation, "smoke" if smoke else None, datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S"), sha[:7]) if part)
    folder = runs / run_id
    folder.mkdir(parents=True)
    (runs / "weights").mkdir(exist_ok=True)
    start = runs / "weights" / config["weights"]
    meta: Dict[str, Any] = {
        "run_id": run_id, "status": "started", "smoke": smoke, "ablation": ablation, "started_utc": now(), "git_sha": sha,
        "config": {"file": Path(config_path).name, "sha256": det_manifest.sha256_of(config_path)}, "manifest": {"id": manifest["id"], "sha256": det_manifest.sha256_of(manifest_path)},
        "classes": det_manifest.class_names(manifest), "marker_classes": manifest["marker_classes"], "versions": versions(ultralytics), "gpu": gpu, "settings": settings, "export": config["export"],
    }  # fmt: skip
    write_meta(folder, meta)
    try:
        model = ultralytics.YOLO(str(start))
        meta["start_weights"] = {"file": config["weights"], "sha256": det_manifest.sha256_of(start) if start.is_file() else None}
        results = model.train(data=str(data / "data.yaml"), project=str(runs), name=run_id, exist_ok=True, **settings)
        best = folder / "weights" / "best.pt"
        if not best.is_file():
            raise TrainError("the training ended and left no weights/best.pt")
        meta["results"] = {str(key): _plain(value) for key, value in (getattr(results, "results_dict", None) or {}).items()}
        meta["weights"] = {"file": "weights/best.pt", "sha256": det_manifest.sha256_of(best)}
        meta["status"] = "finished"
    except BaseException as error:
        meta.update(status="failed", error=f"{type(error).__name__}: {error}")
        raise
    finally:
        meta["ended_utc"] = now()
        write_meta(folder, meta)
    return folder


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Train the detector from a configuration and a manifest (DAT-03).")
    parser.add_argument("--config", required=True)
    parser.add_argument("--data", default=os.environ.get("ARGUS_TRAINING_DATA"), help="the training folder build_dataset.py wrote (or ARGUS_TRAINING_DATA)")
    parser.add_argument("--runs", default=os.environ.get("ARGUS_TRAINING_RUNS"), help="the folder the runs go in, on the team Drive (or ARGUS_TRAINING_RUNS)")
    parser.add_argument("--smoke", action="store_true", help="one short epoch, to see that everything is in place")
    parser.add_argument("--ablation", help="one of the configuration's ablations")
    parser.add_argument("--manifests", default=str(det_manifest.FOLDER), help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    try:
        if not args.data or not args.runs:
            raise TrainError("--data and --runs are needed, or ARGUS_TRAINING_DATA and ARGUS_TRAINING_RUNS")
        folder = train(args.config, args.data, args.runs, args.smoke, args.ablation, args.manifests)
    except Exception as error:  # noqa: BLE001  (Ultralytics and torch raise what they like; the run's record has it too)
        print(f"train: {type(error).__name__}: {error}", file=sys.stderr)
        return 2
    print(f"trained: {folder}")
    print("a smoke run: not a model to use" if args.smoke else f"next: python3 tools/training/export.py --run {folder}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
