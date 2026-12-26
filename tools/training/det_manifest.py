"""The manifest of one version of the detection dataset (DAT-01). No ROS.

`manifests/det-<YYYY>.<n>.yaml` is what the repo keeps of a dataset: where
each master frame is under the team Drive's folder with its sha256, the
class numbers, which flights are in which split, and the counts. The frames
stay on the Drive. A manifest is never written over: a changed dataset is a
new number.
"""

from __future__ import annotations

import hashlib
import re
from pathlib import Path
from typing import Any, Dict, List

import yaml

import det_schema
from det_splits import SPLITS

FOLDER = Path(__file__).resolve().parent / "manifests"
ID = re.compile(r"det-20\d\d\.[1-9]\d*")
KEYS = ("id", "schema", "drive_folder", "labels", "marker_classes", "classes", "splits", "label_files_sha256", "files")


class ManifestError(ValueError):
    """The manifest is not whole, or not the files'. The message says why."""


def sha256_of(path: Any) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as file:
        for block in iter(lambda: file.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def path_for(identifier: str, folder: Any = FOLDER) -> Path:
    """Where a new manifest of this name goes. Refuses a name that is not one, or that is taken."""
    if not ID.fullmatch(str(identifier)):
        raise ManifestError(f"a manifest is named det-<YYYY>.<n>, not {identifier!r}")
    path = Path(folder) / f"{identifier}.yaml"
    if path.exists():
        raise ManifestError(f"{identifier} exists ({path.name}): a changed dataset is a new number")
    return path


def write(manifest: Dict[str, Any], path: Any) -> None:
    check(manifest)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    text = "# Written by tools/training/build_dataset.py. The frames are on the team Drive; not edited by hand.\n"
    with open(path, "x", encoding="utf-8") as file:
        file.write(text + yaml.safe_dump(manifest, sort_keys=False, width=200))


def check(manifest: Any) -> None:
    if not isinstance(manifest, dict):
        raise ManifestError("the manifest is not a mapping")
    missing = [key for key in KEYS if key not in manifest]
    if missing:
        raise ManifestError(f"the manifest has no {', '.join(missing)}")
    if not ID.fullmatch(str(manifest["id"])):
        raise ManifestError(f"a manifest is named det-<YYYY>.<n>, not {manifest['id']!r}")
    names = [manifest["classes"].get(number) for number in range(len(manifest["classes"]))]
    if not names or any(name not in det_schema.CLASSES for name in names):
        raise ManifestError(f"the class map {manifest['classes']} is not numbers from 0 to classes of the dataset")
    if set(manifest["splits"]) != set(SPLITS):
        raise ManifestError(f"the splits are {', '.join(SPLITS)}, not {', '.join(manifest['splits'])}")
    for entry in manifest["files"]:
        if det_schema.relative_path_problem(entry.get("path")) or not re.fullmatch(r"[0-9a-f]{64}", str(entry.get("sha256"))) or entry.get("split") not in SPLITS:
            raise ManifestError(f"file {entry!r} needs a path under the Drive folder, a sha256 and a split")
    for split in SPLITS:
        listed = sum(entry["split"] == split for entry in manifest["files"])
        if listed != manifest["splits"][split]["images"]:
            raise ManifestError(f"split {split} counts {manifest['splits'][split]['images']} images and lists {listed}")


def load(path: Any) -> Dict[str, Any]:
    try:
        manifest = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as error:
        raise ManifestError(f"the manifest at {path} could not be read ({error})") from error
    check(manifest)
    return manifest


def class_names(manifest: Dict[str, Any]) -> List[str]:
    return [manifest["classes"][number] for number in range(len(manifest["classes"]))]


def problems_with_files(manifest: Dict[str, Any], frames: Any, split: str = "") -> List[str]:
    """The manifest's frames that are not under `frames`, or are not the ones it was made from."""
    found = []
    for entry in manifest["files"]:
        if split and entry["split"] != split:
            continue
        path = Path(frames) / entry["path"]
        if not path.is_file():
            found.append(f"{entry['path']} is not there")
        elif sha256_of(path) != entry["sha256"]:
            found.append(f"{entry['path']} has another sha256 than the manifest's")
    return found


def data_file(manifest: Dict[str, Any]) -> Dict[str, Any]:
    """What a training folder's data.yaml says: where Ultralytics finds each split, and the classes."""
    return {**{split: f"images/{split}" for split in SPLITS}, "names": dict(manifest["classes"])}


def label_files_sha256(folder: Any) -> str:
    """One hash over every label file of a training folder, names and contents."""
    digest = hashlib.sha256()
    root = Path(folder) / "labels"
    for path in sorted(root.rglob("*.txt"), key=lambda item: item.relative_to(root).as_posix()):
        digest.update(path.relative_to(root).as_posix().encode() + b"\0" + path.read_bytes() + b"\0")
    return digest.hexdigest()


def problems_with_folder(manifest: Dict[str, Any], folder: Any) -> List[str]:
    """What in a training folder is not what the manifest's build made: its data.yaml, its labels, or the number of its pictures."""
    found = []
    try:
        listed = yaml.safe_load((Path(folder) / "data.yaml").read_text(encoding="utf-8"))
    except (OSError, ValueError, yaml.YAMLError):
        listed = None
    if listed != data_file(manifest):
        found.append("its data.yaml is not the one the build wrote: another could train on the held-out days")
    if label_files_sha256(folder) != manifest["label_files_sha256"]:
        found.append("its labels are not the ones the manifest was written for")
    for split in SPLITS:
        pictures = len(list((Path(folder) / "images" / split).glob("*.png")))
        if pictures != manifest["splits"][split]["images"]:
            found.append(f"it has {pictures} {split} pictures and the manifest {manifest['splits'][split]['images']}")
    return found
