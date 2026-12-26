"""The dataset's rules and its build (DAT-01), on frames drawn in the test."""

import copy
import json

import cv2
import numpy as np
import pytest
import yaml
from training_fixtures import HEIGHT, WIDTH, annotation, draw_marker, ground, image_record, master, small_dataset, square

import build_dataset  # noqa: E402  (training_fixtures puts tools/training on the path)
import det_manifest
import det_schema
import det_splits
import synth_targets
from argus_localisation import shrink
from drone_mission_core import detection_contract as contract


def problems_with(note=None, image=None, **changes):
    """The schema's complaints about one marker in one frame, after `changes` to its annotation and `image` to its frame."""
    note = note or annotation(1, 1, 1, square(1000.0, 800.0, 150.0, 30.0), digit=4, rotation_deg=30.0)
    record = master([image_record(1, "f1", **(image or {}))], [{**note, **changes}], [{"id": "f1", "day": "2027-03-06"}])
    return det_schema.problems(record)


# --- the schema ----------------------------------------------------------------------------------------------


def test_the_classes_are_the_contracts_names_and_two_ways_of_training_the_markers():
    assert det_schema.CLASSES == ("marker", "boundary_marker", "bullseye", "green_x", "bucket") and set(det_schema.CLASSES) <= set(contract.CLASSES)
    assert det_schema.trained_classes("separate") == det_schema.CLASSES
    assert det_schema.trained_classes("merged") == ("marker", "bullseye", "green_x", "bucket")
    assert det_schema.trained_as("boundary_marker", "merged") == "marker" and det_schema.trained_as("boundary_marker", "separate") == "boundary_marker"
    with pytest.raises(det_schema.SchemaError, match="separate or merged"):
        det_schema.trained_classes("both")


def test_a_whole_label_passes_and_each_field_is_asked_for():
    assert problems_with() == []
    for field in ("flight_id", "capture_ns", "height_m", "pose", "rectified", "K", "source", "label_status", "labelled_classes", "background", "marker_layout"):
        record = master([image_record(1, "f1")], [], [{"id": "f1", "day": "2027-03-06"}])
        del record["images"][0][field]
        assert any(field in problem for problem in det_schema.problems(record)), field
    for field in ("truncated", "visible_fraction", "digit", "rotation_deg", "corners"):
        record = master([image_record(1, "f1")], [annotation(1, 1, 1, square(1000.0, 800.0, 150.0))], [{"id": "f1", "day": "2027-03-06"}])
        del record["annotations"][0][field]
        assert any(field in problem for problem in det_schema.problems(record)), field


@pytest.mark.parametrize(
    "changes, words",
    [
        ({"image": {"width": 1280, "height": 720}}, "3840 x 2160"),  # a tile or a shrunk frame is not a master
        ({"image": {"source": "internet"}}, "source"),
        ({"image": {"label_status": "fine"}}, "label_status"),
        ({"image": {"labelled_classes": ["kite"]}}, "labelled_classes"),
        ({"image": {"labelled_classes": ["bullseye"]}}, "not among its labelled_classes"),
        ({"image": {"K": [1.0, 2.0]}}, "K"),
        ({"image": {"height_m": -3.0}}, "height_m"),
        ({"image": {"flight_id": "f9"}}, "flight 'f9'"),
        ({"image": {"file_name": "https://drive.example/f1.jpg?key=abc"}}, "file_name"),
        ({"image": {"file_name": "../f1.jpg"}}, "file_name"),
        ({"category_id": 9}, "category"),
        ({"digit": 12}, "digit"),
        ({"rotation_deg": 75.0}, "rotation_deg"),  # not what its corners say
        ({"bbox": [900.0, 700.0, 300.0, 300.0]}, "printed area"),
        ({"bbox": [900.0, 700.0, 0.0, 10.0]}, "bbox"),
        ({"corners": [[1.0, 2.0]]}, "corners"),
        ({"corners": square(1000.0, 800.0, 150.0, 30.0)[::-1]}, "clockwise"),
    ],
)
def test_what_breaks_a_rule_is_named(changes, words):
    image = changes.pop("image", None)
    found = problems_with(image=image, **changes)
    assert any(words in problem for problem in found), found


def test_only_a_numbered_marker_has_a_digit():
    boundary = annotation(1, 1, 2, square(1000.0, 800.0, 300.0), digit=4)
    assert any("digit" in problem for problem in problems_with(boundary))
    assert problems_with(digit="unreadable") == [] and problems_with(digit=None) == []


def test_a_cut_target_is_labelled_from_30_percent_in_view_and_says_so():
    """A marker over the left edge: `left` is where its centre is, of a side of 200 px."""

    def cut(centre_x, **changes):
        return problems_with(annotation(1, 1, 1, square(centre_x, 800.0, 200.0), **changes))

    assert cut(-30.0, truncated=True) == []  # 35% in view
    assert any("30%" in problem for problem in cut(-50.0, truncated=True))  # 25%
    assert any("truncated" in problem for problem in cut(-30.0))
    assert any("truncated" in problem for problem in problems_with(annotation(1, 1, 1, square(1000.0, 800.0, 200.0), truncated=True)))
    assert det_schema.visible_fraction(square(-30.0, 800.0, 200.0), WIDTH, HEIGHT) == pytest.approx(0.35)
    assert det_schema.visible_fraction(square(0.0, 0.0, 200.0, 45.0), WIDTH, HEIGHT) == pytest.approx(0.25)
    # Without corners the share in view is the labeller's own.
    mat = annotation(1, 1, 3, bbox=[0.0, 300.0, 400.0, 900.0])
    assert any("truncated" in problem for problem in problems_with(mat))
    assert any("visible_fraction" in problem for problem in problems_with(mat, truncated=True))
    assert problems_with(mat, truncated=True, visible_fraction=0.4) == []
    assert any("30%" in problem for problem in problems_with(mat, truncated=True, visible_fraction=0.2))


def test_a_drawn_marker_must_have_the_rules_layout():
    """The rules put the digit in the right-hand white triangle, underlined. A picture of the centred digit is not to be trained on."""
    assert any("marker_layout" in problem for problem in problems_with(image={"source": "synth_p1", "marker_layout": "digit_centred"}))
    assert problems_with(image={"source": "synth_p1"}) == []


def test_a_frame_with_a_marker_says_where_its_digit_is_printed():
    assert any("marker_layout" in problem for problem in problems_with(image={"source": "synth_p1", "marker_layout": "none"}))
    boundary = annotation(1, 1, 2, square(1000.0, 800.0, 300.0))
    assert problems_with(boundary, image={"marker_layout": "none"}) == []


@pytest.mark.parametrize("day", ["2027-3-13", "13 March", "", 20270313])
def test_a_day_is_written_one_way(day):
    """One field day under two names would be held out under one and trained on under the other."""
    record = master([image_record(1, "f1")], [], [{"id": "f1", "day": day}])
    assert any("YYYY-MM-DD" in problem for problem in det_schema.problems(record))


def test_the_digit_is_looked_for_in_the_right_hand_white_triangle():
    corners = square(1000.0, 800.0, 200.0, 70.0)
    rules = draw_marker(ground(1), corners, 8)
    centred = draw_marker(ground(1), corners, 8, lambda **settings: synth_targets.SurveyMarker(centred=True, **settings))
    assert det_schema.digit_is_on_the_right(rules, corners) and not det_schema.digit_is_on_the_right(centred, corners)
    for quarter in (1, 2, 3):  # corners that start at another corner say the digit stands another way
        assert not det_schema.digit_is_on_the_right(rules, corners[quarter:] + corners[:quarter])


# --- the splits ----------------------------------------------------------------------------------------------


def flights(days):
    return [{"id": f"{day}-f{number}", "day": day} for day, count in days.items() for number in range(count)]


def test_whole_days_are_held_out_and_about_15_percent_of_the_rest_validates():
    split = det_splits.assign(flights({"d1": 12, "d2": 8, "d3": 5}), test_days=["d3"], seed=0)
    assert {flight for flight, name in split.items() if name == "test"} == {f"d3-f{number}" for number in range(5)}
    assert sum(name == "val" for name in split.values()) == 3 and sum(name == "train" for name in split.values()) == 17
    assert split == det_splits.assign(flights({"d1": 12, "d2": 8, "d3": 5})[::-1], test_days=["d3"], seed=0)
    assert split != det_splits.assign(flights({"d1": 12, "d2": 8, "d3": 5}), test_days=["d3"], seed=3)
    named = det_splits.assign(flights({"d1": 4, "d2": 1}), test_days=["d2"], val_flights=["d1-f2"])
    assert [flight for flight, name in named.items() if name == "val"] == ["d1-f2"]


def test_a_split_that_cannot_be_made_is_refused():
    with pytest.raises(det_splits.SplitError, match="d9"):
        det_splits.assign(flights({"d1": 4}), test_days=["d9"])
    with pytest.raises(det_splits.SplitError, match="d2-f0"):
        det_splits.assign(flights({"d1": 4, "d2": 1}), test_days=["d2"], val_flights=["d2-f0"])
    with pytest.raises(det_splits.SplitError, match="two flights"):
        det_splits.assign(flights({"d1": 1, "d2": 1}), test_days=["d2"])


def test_near_copies_are_found_across_splits_only():
    frame = ground(1)
    again = cv2.convertScaleAbs(cv2.GaussianBlur(frame, (9, 9), 0), alpha=1.05, beta=4)
    hashes = {"a": det_splits.phash(frame), "b": det_splits.phash(again), "c": det_splits.phash(ground(2))}
    assert det_splits.distance(hashes["a"], hashes["b"]) <= 6 < det_splits.distance(hashes["a"], hashes["c"])
    pairs = det_splits.near_duplicates(hashes, {"a": "train", "b": "val", "c": "test"})
    assert [(first, second) for first, second, _bits in pairs] == [("a", "b")]
    assert det_splits.near_duplicates(hashes, {"a": "train", "b": "train", "c": "test"}) == []
    assert det_splits.near_duplicates({"a": 0b111111, "b": 0, "c": 0b1111111}, {"a": "train", "b": "val", "c": "train"}) == [("a", "b", 6)]


# --- the build -----------------------------------------------------------------------------------------------


@pytest.fixture(scope="module")
def built(tmp_path_factory):
    folder = tmp_path_factory.mktemp("det")
    labels, frames, record = small_dataset(folder)
    result = build_dataset.build(labels, frames, folder / "out", "det-2027.1", test_days=["2027-03-13"], manifests=folder / "manifests", drive_folder="det/masters")
    return folder, labels, frames, record, result


def test_training_pictures_are_the_flight_nodes_own_shrink_and_labels_a_third(built):
    folder, _labels, frames, record, _result = built
    manifest = det_manifest.load(folder / "manifests" / "det-2027.1.yaml")
    for image in record["images"]:
        split = next(entry["split"] for entry in manifest["files"] if entry["path"] == image["file_name"])
        stem = image["file_name"].replace("/", "__")[: -len(".jpg")]
        small = cv2.imread(str(folder / "out" / "images" / split / f"{stem}.png"))
        assert small.shape == (720, 1280, 3) and np.array_equal(small, shrink.shrink_for_detector(cv2.imread(str(frames / image["file_name"]))))
        rows = [line.split() for line in (folder / "out" / "labels" / split / f"{stem}.txt").read_text().splitlines()]
        notes = [note for note in record["annotations"] if note["image_id"] == image["id"]]
        assert [int(row[0]) for row in rows] == [note["category_id"] - 1 for note in notes]
        for row, note in zip(rows, notes):
            x, y, w, h = note["bbox"]
            cx, cy, width, height = (float(value) * size for value, size in zip(row[1:], (1280, 720, 1280, 720)))
            assert (cx, cy, width, height) == pytest.approx(((x + w / 2) / 3, (y + h / 2) / 3, w / 3, h / 3), abs=1e-3)


def test_the_ultralytics_folder_names_the_classes_in_order(built):
    folder = built[0]
    data = yaml.safe_load((folder / "out" / "data.yaml").read_text())
    assert data["names"] == {0: "marker", 1: "boundary_marker", 2: "bullseye", 3: "green_x", 4: "bucket"}
    assert (data["train"], data["val"], data["test"]) == ("images/train", "images/val", "images/test")


def test_the_manifest_lists_files_hashes_splits_classes_and_counts(built):
    folder, labels, frames, record, result = built
    manifest = det_manifest.load(folder / "manifests" / "det-2027.1.yaml")
    assert manifest["id"] == "det-2027.1" and manifest["drive_folder"] == "det/masters" and manifest["marker_classes"] == "separate"
    assert manifest["classes"] == {0: "marker", 1: "boundary_marker", 2: "bullseye", 3: "green_x", 4: "bucket"}
    assert {entry["path"] for entry in manifest["files"]} == {image["file_name"] for image in record["images"]}
    assert all(entry["sha256"] == det_manifest.sha256_of(frames / entry["path"]) for entry in manifest["files"])
    assert manifest["labels"]["path"] == "labels.json" and manifest["labels"]["sha256"] == det_manifest.sha256_of(labels)
    assert manifest["splits"]["test"]["flights"] == ["2027-03-13-f6"] and manifest["splits"]["val"]["images"] == 1 and manifest["splits"]["train"]["images"] == 4
    assert manifest["splits"]["train"]["objects"] == {"marker": 4, "boundary_marker": 4, "bullseye": 0, "green_x": 0, "bucket": 0}
    assert (folder / "out" / "manifest.yaml").read_bytes() == (folder / "manifests" / "det-2027.1.yaml").read_bytes()
    assert det_manifest.problems_with_files(manifest, frames) == [] and det_manifest.problems_with_folder(manifest, folder / "out") == []
    assert result.warnings == []


def test_a_manifest_is_not_written_over_and_a_changed_file_is_seen(built, tmp_path):
    folder, labels, frames, _record, _result = built
    with pytest.raises(det_manifest.ManifestError, match="det-2027.1.*exists"):
        build_dataset.build(labels, frames, tmp_path / "again", "det-2027.1", test_days=["2027-03-13"], manifests=folder / "manifests")
    assert not (tmp_path / "again").exists()
    manifest = copy.deepcopy(det_manifest.load(folder / "manifests" / "det-2027.1.yaml"))
    manifest["files"][0]["sha256"] = "0" * 64
    manifest["files"][1]["path"] = "gone.jpg"
    found = det_manifest.problems_with_files(manifest, frames)
    assert len(found) == 2 and "sha256" in found[0] and "gone.jpg" in found[1]
    label = next((folder / "out" / "labels" / "train").glob("*.txt"))
    kept = label.read_text()
    label.write_text(kept.replace("0 ", "1 ", 1))
    try:
        assert any("labels" in problem for problem in det_manifest.problems_with_folder(det_manifest.load(folder / "out" / "manifest.yaml"), folder / "out"))
    finally:
        label.write_text(kept)


@pytest.mark.parametrize("identifier", ["det-27.1", "2027.1", "det-2027.1 b", "../det-2027.1"])
def test_a_manifests_name_is_its_year_and_number(built, tmp_path, identifier):
    with pytest.raises(det_manifest.ManifestError, match="det-<YYYY>.<n>"):
        build_dataset.build(built[1], built[2], tmp_path / "out", identifier, test_days=["2027-03-13"], manifests=tmp_path)


def rebuilt(built, tmp_path, change, **settings):
    """The build again, after `change` has been made to a copy of the master labels."""
    record = copy.deepcopy(built[3])
    change(record)
    labels = tmp_path / "labels.json"
    labels.write_text(json.dumps(record))
    settings = {"test_days": ["2027-03-13"], "manifests": tmp_path / "manifests", "drive_folder": "det/masters", **settings}
    return build_dataset.build(labels, built[2], tmp_path / "out", "det-2027.2", **settings)


def test_a_merged_marker_class_is_one_number_for_both_and_the_master_keeps_two(built, tmp_path):
    rebuilt(built, tmp_path, lambda record: None, marker_classes="merged")
    data = yaml.safe_load((tmp_path / "out" / "data.yaml").read_text())
    assert data["names"] == {0: "marker", 1: "bullseye", 2: "green_x", 3: "bucket"}
    numbers = {line.split()[0] for path in (tmp_path / "out" / "labels").rglob("*.txt") for line in path.read_text().splitlines()}
    assert numbers == {"0"} and det_manifest.load(tmp_path / "manifests" / "det-2027.2.yaml")["marker_classes"] == "merged"


def test_the_same_scene_in_two_splits_fails_the_build_and_leaves_nothing(built, tmp_path):
    def copy_of_a_test_frame(record):
        record["images"][0]["file_name"] = record["images"][5]["file_name"].replace("frame", "copy")

    frame = built[2] / built[3]["images"][5]["file_name"]
    twin = frame.with_name(frame.name.replace("frame", "copy"))
    cv2.imwrite(str(twin), cv2.imread(str(frame)), [cv2.IMWRITE_JPEG_QUALITY, 70])
    with pytest.raises(build_dataset.BuildError, match="nearly the same picture"):
        rebuilt(built, tmp_path, copy_of_a_test_frame)
    assert not (tmp_path / "out").exists() and not (tmp_path / "manifests" / "det-2027.2.yaml").exists()


def test_only_reviewed_labels_train_and_only_hand_checked_ones_test(built, tmp_path):
    def status(number, value):
        return lambda record: record["images"][number].update(label_status=value)

    with pytest.raises(build_dataset.BuildError, match="hand_checked"):
        rebuilt(built, tmp_path, status(5, "reviewed"))
    with pytest.raises(build_dataset.BuildError, match="unreviewed"):
        rebuilt(built, tmp_path, status(0, "unreviewed"))
    rebuilt(built, tmp_path, status(0, "reviewed"))


def test_a_frame_whose_other_targets_nobody_labelled_does_not_teach_that_there_are_none(built, tmp_path):
    def markers_only(record):
        for image in record["images"]:
            image["labelled_classes"] = ["marker"]
        record["annotations"] = [note for note in record["annotations"] if note["category_id"] == 1]

    with pytest.raises(build_dataset.BuildError, match="bullseye"):
        rebuilt(built, tmp_path, markers_only)
    rebuilt(built, tmp_path, markers_only, classes=["marker"])
    assert yaml.safe_load((tmp_path / "out" / "data.yaml").read_text())["names"] == {0: "marker"}


def test_a_test_frame_needs_its_height(built, tmp_path):
    with pytest.raises(build_dataset.BuildError, match="height_m"):
        rebuilt(built, tmp_path, lambda record: record["images"][5].update(height_m=None))
    rebuilt(built, tmp_path, lambda record: record["images"][0].update(height_m=None))


def test_corners_that_start_at_the_wrong_corner_are_pointed_out(built, tmp_path):
    def turned(record):
        note = record["annotations"][0]
        note.update(corners=note["corners"][2:] + note["corners"][:2], rotation_deg=note["rotation_deg"] + 180.0)

    result = rebuilt(built, tmp_path, turned)
    assert len(result.warnings) == 1 and "right-hand" in result.warnings[0]


def test_markers_without_corners_and_a_dataset_without_a_test_are_pointed_out(built, tmp_path):
    def no_corners(record):
        record["annotations"][0].update(corners=None, rotation_deg=None)

    result = rebuilt(built, tmp_path, no_corners, test_days=[])
    assert len(result.warnings) == 2 and any("1 marker(s) have no corners" in warning for warning in result.warnings) and any("no test" in warning for warning in result.warnings)
    assert "no test" in result.summary() and result.manifest["splits"]["test"]["images"] == 0


def test_a_tile_is_refused_whatever_its_label_says_of_its_size(built, tmp_path):
    tile = built[2] / "2027-03-06-f1" / "tile.jpg"
    cv2.imwrite(str(tile), ground(50)[:1280, :1280])
    with pytest.raises(build_dataset.BuildError, match="1280 x 1280 on the disk"):
        rebuilt(built, tmp_path, lambda record: record["images"][0].update(file_name="2027-03-06-f1/tile.jpg"))


def test_a_manifest_says_where_on_the_drive_its_frames_are(built, tmp_path):
    for folder in ("", "https://drive.example/d?key=abc"):
        with pytest.raises(build_dataset.BuildError, match="--drive-folder"):
            rebuilt(built, tmp_path, lambda record: None, drive_folder=folder)
    assert not (tmp_path / "out").exists()


def test_a_dataset_is_not_built_inside_the_repo(built):
    with pytest.raises(build_dataset.BuildError, match="outside the repo"):
        build_dataset.build(built[1], built[2], build_dataset.REPO / "det_out", "det-2027.3", test_days=["2027-03-13"], manifests=built[0] / "manifests")


def test_a_build_that_fails_half_way_leaves_no_half_dataset(built, tmp_path, monkeypatch):
    (tmp_path / "out").mkdir()
    monkeypatch.setattr(det_manifest, "write", lambda *_args: (_ for _ in ()).throw(OSError("disk full")))
    with pytest.raises(OSError, match="disk full"):
        rebuilt(built, tmp_path, lambda record: None)
    assert list((tmp_path / "out").iterdir()) == [] and not (tmp_path / "manifests").exists()


def test_the_command_builds_and_says_what_it_made_or_why_not(built, tmp_path, capsys):
    arguments = ["--labels", str(built[1]), "--images", str(built[2]), "--out", str(tmp_path / "out"), "--id", "det-2027.4", "--manifests", str(tmp_path / "m"), "--test-days", "2027-03-13"]
    assert build_dataset.main(arguments + ["--check-only"]) == 0 and not (tmp_path / "out").exists()
    assert "6 images" in capsys.readouterr().out
    assert build_dataset.main(arguments) == 2 and "--drive-folder" in capsys.readouterr().err
    arguments += ["--drive-folder", "det/masters"]
    assert build_dataset.main(arguments) == 0 and (tmp_path / "m" / "det-2027.4.yaml").is_file()
    assert "det-2027.4" in capsys.readouterr().out
    assert build_dataset.main(arguments) == 2 and "exists" in capsys.readouterr().err
