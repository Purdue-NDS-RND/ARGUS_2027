#!/usr/bin/env python3
"""Make a training folder and its manifest from master labels and full frames (DAT-01). No ROS.

  python3 tools/training/build_dataset.py --labels <labels.json> --images <frames' folder> --out <new folder> \\
      --id det-2027.2 --test-days 2027-03-13 --drive-folder det/masters [--val-flights ...] [--marker-classes merged] [--classes marker ...] [--check-only]

The labels are a master (det_schema.py, README.md); the frames are the full
3840 x 2160 ones its `file_name`s lead to under `--images`. It checks
everything first and writes nothing if anything is wrong:

  - the labels keep the dataset's rules;
  - a training or validation frame's labels were reviewed, a test frame's
    hand-checked, and a test frame has its height and camera matrix;
  - every class the detector is to learn was looked for in every frame
    (`labelled_classes`): a bullseye nobody labelled teaches that it is
    ground;
  - no two frames of different splits are nearly the same picture.

Then it writes the Ultralytics folder: each frame through the flight node's
own `shrink_for_detector` (1280 x 720, INTER_AREA), kept without loss as
PNG; its labels at a third; `data.yaml`; and the manifest, in the folder and
under tools/training/manifests/. The manifest's paths start from
`--drive-folder`, where the labels file goes too.

Exit code 0 when built (or, with --check-only, when it could be), 2 when not.
"""

from __future__ import annotations

import argparse
import shutil
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence

REPO = Path(__file__).resolve().parents[2]
for folder in (Path(__file__).resolve().parent, *(REPO / "src" / package for package in ("argus_localisation", "drone_mission_core"))):
    if str(folder) not in sys.path:
        sys.path.insert(0, str(folder))

import det_manifest  # noqa: E402
import det_schema  # noqa: E402
import det_splits  # noqa: E402

TRAINABLE = ("reviewed", "hand_checked")


class BuildError(ValueError):
    """The dataset cannot be built. The message says why."""


@dataclass
class BuildResult:
    manifest: Dict[str, Any]
    manifest_path: Optional[Path] = None  # None: only checked
    warnings: List[str] = field(default_factory=list)

    def summary(self) -> str:
        splits = self.manifest["splits"]
        lines = [f"{self.manifest['id']}: {len(self.manifest['files'])} images, classes {', '.join(det_manifest.class_names(self.manifest))}"]
        lines += [f"  {name}: {len(split['flights'])} flight(s), {split['images']} images, " + ", ".join(f"{count} {kind}" for kind, count in split["objects"].items()) for name, split in splits.items()]
        return "\n".join(lines + [f"  look at: {warning}" for warning in self.warnings])


def outside_the_repo(path: Any) -> Path:
    path = Path(path).expanduser().resolve()
    if path == REPO or REPO in path.parents:
        raise BuildError(f"{path.name}: the folder must be outside the repo, which is public and holds no dataset")
    return path


def picture_name(file_name: str) -> str:
    """A frame's name in the training folder: its path with the folders joined on."""
    return Path(file_name).with_suffix("").as_posix().replace("/", "__")


def _read(path: Path) -> Any:
    import cv2

    image = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if image is None:
        raise BuildError(f"{path.name} is not at {path.parent.name}/, or is not a picture")
    if (image.shape[1], image.shape[0]) != det_schema.MASTER_SIZE:
        raise BuildError(f"{path.name} is {image.shape[1]} x {image.shape[0]} on the disk: a master is the full 3840 x 2160 frame")
    return image


def _use_problems(image: Dict[str, Any], split: str, classes: Sequence[str]) -> List[str]:
    found = []
    status = image["label_status"]
    if split == "test" and status != "hand_checked":
        found.append(f"its labels are {status}: a test frame's must be hand_checked")
    elif status not in TRAINABLE:
        found.append(f"its labels are {status}: they must be reviewed before they train or validate")
    if split == "test" and (image["height_m"] is None or image["K"] is None):
        found.append("a test frame needs height_m and K: recall is scored by height and by size on the ground")
    unlabelled = [name for name in classes if name not in image["labelled_classes"]]
    if unlabelled:
        found.append(f"nobody looked for {', '.join(unlabelled)} in it (labelled_classes)")
    return found


def label_lines(notes: Sequence[Dict[str, Any]], names: Sequence[str], marker_classes: str) -> List[str]:
    """The Ultralytics lines of one frame: class number, then the box's centre and size as shares of the shrunk picture."""
    from argus_localisation import shrink

    scale = shrink.label_scale(det_schema.MASTER_SIZE)
    width, height = shrink.DETECTOR_SIZE
    lines = []
    for note in notes:
        x, y, w, h = (float(value) * scale for value in note["bbox"])
        x0, y0, x1, y1 = max(0.0, x), max(0.0, y), min(float(width), x + w), min(float(height), y + h)
        number = list(names).index(det_schema.trained_as(det_schema.class_of(note), marker_classes))
        lines.append(f"{number} {(x0 + x1) / 2.0 / width:.8f} {(y0 + y1) / 2.0 / height:.8f} {(x1 - x0) / width:.8f} {(y1 - y0) / height:.8f}")
    return lines


def build(labels: Any, images: Any, out: Any, identifier: str, test_days: Sequence[str], val_flights: Optional[Sequence[str]] = None, marker_classes: str = "separate",
          classes: Sequence[str] = det_schema.CLASSES, seed: int = 0, manifests: Any = det_manifest.FOLDER, drive_folder: str = "", check_only: bool = False) -> BuildResult:  # fmt: skip
    import cv2
    import yaml
    from argus_localisation import shrink

    images = Path(images)
    manifest_path = det_manifest.path_for(identifier, manifests)
    out = outside_the_repo(out)
    if out.exists() and any(out.iterdir()):
        raise BuildError(f"{out.name} is not empty: a dataset is built into a new folder")
    if det_schema.relative_path_problem(drive_folder) and (drive_folder or not check_only):
        raise BuildError("--drive-folder is the frames' folder on the team Drive, a path and not an address: the manifest says where its frames are")
    names = det_schema.trained_classes(marker_classes, classes)
    master = det_schema.load(labels)
    if not master["images"]:
        raise BuildError("the labels name no frame")
    split_of_flight = det_splits.assign(master["flights"], test_days, val_flights, seed)
    flown = {image["flight_id"] for image in master["images"]}
    objects = {number: [note for note in notes if det_schema.class_of(note) in classes] for number, notes in det_schema.objects_by_image(master).items()}
    problems = [f"{image['file_name']}: {problem}" for image in master["images"] for problem in _use_problems(image, split_of_flight[image["flight_id"]], classes)]
    if problems:
        raise BuildError(f"{len(problems)} problem(s) with how the frames would be used:\n  " + "\n  ".join(problems))

    warnings, files, hashes, pictures = [], [], {}, {}
    for image in master["images"]:
        name, split = image["file_name"], split_of_flight[image["flight_id"]]
        frame = _read(images / name)
        hashes[name] = det_splits.phash(frame)
        files.append({"path": name, "sha256": det_manifest.sha256_of(images / name), "split": split, "flight": image["flight_id"]})
        if picture_name(name) in pictures:
            raise BuildError(f"{name} and {pictures[picture_name(name)]} would have one name in the training folder")
        pictures[picture_name(name)] = name
        for note in objects[image["id"]]:
            if note["corners"] is not None and isinstance(note["digit"], int) and not note["truncated"] and not det_schema.digit_is_on_the_right(frame, note["corners"]):
                warnings.append(f"{name}, annotation {note['id']}: no digit seen in the right-hand white triangle as its corners stand it; do they start at the wrong corner?")
    near = det_splits.near_duplicates(hashes, {entry["path"]: entry["split"] for entry in files})
    if near:
        raise BuildError(f"{len(near)} pair(s) of frames in different splits are nearly the same picture:\n  " + "\n  ".join(f"{a} and {b} ({bits} bits apart)" for a, b, bits in near))

    splits = {}
    for split in det_splits.SPLITS:
        members = [image for image in master["images"] if split_of_flight[image["flight_id"]] == split]
        kinds = [det_schema.class_of(note) for image in members for note in objects[image["id"]]]
        splits[split] = {"flights": sorted(flight for flight in flown if split_of_flight[flight] == split), "images": len(members), "objects": {kind: kinds.count(kind) for kind in classes}}
    bare = sum(note["corners"] is None and det_schema.class_of(note) in det_schema.PLATES for notes in objects.values() for note in notes)
    if bare:
        warnings.append(f"{bare} marker(s) have no corners: nothing here can tell whether their boxes are round the printed area")
    if not splits["test"]["images"]:
        warnings.append("no test split: no field day is held out, and no model can be promoted on this dataset (DAT-05)")
    empty = [split for split in ("train", "val") if not splits[split]["images"]]
    if empty:
        raise BuildError(f"no frame is in {' or '.join(empty)}")
    manifest = {"id": identifier, "schema": det_schema.SCHEMA_VERSION, "drive_folder": drive_folder, "labels": {"path": Path(labels).name, "sha256": det_manifest.sha256_of(labels)},
                "marker_classes": marker_classes, "classes": dict(enumerate(names)), "test_days": sorted(map(str, test_days)), "splits": splits, "label_files_sha256": "", "files": files}  # fmt: skip
    if check_only:
        return BuildResult(manifest, None, warnings)

    made_out = not out.exists()
    try:
        for split in det_splits.SPLITS:
            (out / "images" / split).mkdir(parents=True)
            (out / "labels" / split).mkdir(parents=True)
        for image in master["images"]:
            split, stem = split_of_flight[image["flight_id"]], picture_name(image["file_name"])
            if not cv2.imwrite(str(out / "images" / split / f"{stem}.png"), shrink.shrink_for_detector(_read(images / image["file_name"]))):
                raise BuildError(f"{stem}.png could not be written")
            (out / "labels" / split / f"{stem}.txt").write_text("".join(line + "\n" for line in label_lines(objects[image["id"]], names, marker_classes)))
        data = {**{split: f"images/{split}" for split in det_splits.SPLITS}, "names": dict(enumerate(names))}
        (out / "data.yaml").write_text(yaml.safe_dump(data, sort_keys=False))
        manifest["label_files_sha256"] = det_manifest.label_files_sha256(out)
        det_manifest.write(manifest, out / "manifest.yaml")
        manifest_path.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(out / "manifest.yaml", manifest_path)
    except BaseException:
        for made in list(out.iterdir()) if out.exists() else []:  # half a dataset is not left to be trained on (the folder was new or empty)
            shutil.rmtree(made, ignore_errors=True) if made.is_dir() else made.unlink()
        if made_out and out.exists():
            out.rmdir()
        raise
    return BuildResult(manifest, manifest_path, warnings)


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Make a training folder and its manifest from master labels and full frames (DAT-01).")
    parser.add_argument("--labels", required=True, help="the master labels (COCO JSON, det_schema.py)")
    parser.add_argument("--images", required=True, help="the folder the labels' file names start from: the full frames")
    parser.add_argument("--out", required=True, help="a new folder for the training pictures, outside the repo")
    parser.add_argument("--id", required=True, help="the manifest's name, det-<YYYY>.<n>")
    parser.add_argument("--test-days", nargs="*", default=[], help="the field days held out for the test, whole")
    parser.add_argument("--val-flights", nargs="+", help="the validation flights; without it about 15%% of the training days' flights are taken")
    parser.add_argument("--marker-classes", choices=det_schema.MARKER_CLASSES, default="separate", help="merged: both kinds of marker are trained as 'marker'")
    parser.add_argument("--classes", nargs="+", default=list(det_schema.CLASSES), choices=det_schema.CLASSES, help="the classes to train on, when the frames are not labelled for all")
    parser.add_argument("--seed", type=int, default=0, help="for the choice of validation flights")
    parser.add_argument("--drive-folder", default="", help="the folder on the team Drive that holds the frames and the labels, for the manifest")
    parser.add_argument("--manifests", default=str(det_manifest.FOLDER), help=argparse.SUPPRESS)
    parser.add_argument("--check-only", action="store_true", help="check everything and write nothing")
    args = parser.parse_args(argv)
    try:
        result = build(args.labels, args.images, args.out, args.id, args.test_days, args.val_flights, args.marker_classes, args.classes, args.seed, args.manifests, args.drive_folder, args.check_only)
    except (BuildError, det_schema.SchemaError, det_splits.SplitError, det_manifest.ManifestError) as error:
        print(f"build_dataset: {error}", file=sys.stderr)
        return 2
    print(result.summary())
    print("checked only: nothing was written" if result.manifest_path is None else f"manifest: {result.manifest_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
