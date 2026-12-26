"""The 2026 data's conversion (DAT-02): keys kept out of everything, and an export made here turned into masters and a manifest."""

import csv
import io
import json
import logging
import sys
import traceback
import types
from pathlib import Path

import cv2
import numpy as np
import pytest
from training_fixtures import ROOT, ground

import clean_notebook  # noqa: E402
import convert_roboflow as convert
import det_manifest
import det_schema
import redact

KEY = "dummyRoboflowKey77"  # nobody's key


# --- keys ----------------------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    "address, left",
    [
        (f"https://app.roboflow.com/ds/abc?key={KEY}", "https://app.roboflow.com/ds/abc"),
        (f"https://api.roboflow.com/team/kites/1/coco?api_key={KEY}", "https://api.roboflow.com/team/kites/1/coco"),
        (f"https://api.roboflow.com/a?format=coco&api_key={KEY}&nocache=1", "https://api.roboflow.com/a"),
        (f"https://api.roboflow.com/a?API_KEY={KEY}", "https://api.roboflow.com/a"),
        (f"https://api.roboflow.com/a?api%5Fkey={KEY}", "https://api.roboflow.com/a"),
        (f"https://api.roboflow.com/a#access_token={KEY}", "https://api.roboflow.com/a"),
        ("https://someone:" + KEY + "@api.roboflow.com/a",  # in pieces, so that this file does not trip scripts/secret_scan.py
         "https://api.roboflow.com/a"),
        (f"https://storage.example.com/x.zip?X-Goog-Signature={KEY}&X-Goog-Expires=9", "https://storage.example.com/x.zip"),
        (f"app.roboflow.com/ds/abc?key={KEY}", "app.roboflow.com/ds/abc?key=<removed>"),
        (f"curl -L 'https://app.roboflow.com/ds/abc?key={KEY}' > a.zip", "curl -L 'https://app.roboflow.com/ds/abc' > a.zip"),
        (f"https://a.example/x&amp;key={KEY}", "https://a.example/x&amp;key=<removed>"),
        (f"https://a.example/x\\u0026api_key={KEY}", "https://a.example/x\\u0026api_key=<removed>"),
    ],
)
def test_a_key_is_stripped_from_an_address(address, left):
    assert redact.strip_keys(address) == left


@pytest.mark.parametrize(
    "line",
    [
        f'rf = Roboflow(api_key="{KEY}")',
        f"rf = Roboflow('{KEY}')",
        f"!export ROBOFLOW_API_KEY={KEY}",
        f"%env ROBOFLOW_API_KEY {KEY}",
        f'os.environ["ROBOFLOW_API_KEY"] = "{KEY}"',
        f'{{"api_key": "{KEY}"}}',
        f"roboflow download --api-key {KEY}",
        f"-H 'Authorization: Bearer {KEY}'",
        f"os.environ.setdefault('ROBOFLOW_API_KEY', '{KEY}')",
        f"setx ROBOFLOW_API_KEY {KEY}",
        f"wget app.roboflow.com/ds/abc\\?key\\={KEY}",
        f"https://app.roboflow.com/ds/abc?\nkey={KEY}",
        f"publishable_key={KEY}",
        f"requests.get(address, params=dict(key='{KEY}'))",
        f'Roboflow(\n    "{KEY}")',
        f'"source": ["Roboflow(api_key=\\"{KEY}\\")"]',
    ],
)
def test_a_key_is_stripped_wherever_code_puts_one(line):
    assert KEY not in redact.strip_keys(line) and "<removed>" in redact.strip_keys(line)


def test_plain_text_and_plain_addresses_are_left_and_a_known_key_goes_wherever_it_is():
    text = "key frames: 12, monkey=3, sort(key=lambda item: item[0]), the token, then the secret: see https://docs.example.com/a/b and tokens in the text"
    assert redact.strip_keys(text) == text
    assert redact.strip_keys(f"refused: {KEY} is not valid", [KEY]) == "refused: <removed> is not valid"


def notebook():
    return {
        "nbformat": 4,
        "nbformat_minor": 5,
        "metadata": {"colab": {"name": "train.ipynb", "authuser": "9"}, "kernelspec": {"name": "python3", "display_name": "Python 3"}},
        "cells": [
            {"cell_type": "code", "execution_count": 3, "metadata": {"id": "x"}, "outputs": [{"text": [f"saved with {KEY}"]}],
             "source": [f'!curl -L "https://app.roboflow.com/ds/abc?key={KEY}" > r.zip\n', f'rf = Roboflow(api_key="{KEY}")\n', "min_area_ratio = 0.1\n"]},
            {"cell_type": "markdown", "metadata": {}, "attachments": {"a.png": {}}, "source": "See https://colab.example.com/drive/1AbC for the run."},
        ],
    }  # fmt: skip


def test_a_notebook_is_cleaned_of_keys_addresses_outputs_and_whose_it_was(tmp_path):
    source, out = tmp_path / "old.ipynb", tmp_path / "clean.ipynb"
    source.write_text(json.dumps(notebook()))
    assert clean_notebook.main([str(source), "--out", str(out)]) == 0
    text = out.read_text()
    assert KEY not in text and "http" not in text and "roboflow.com" not in text and "authuser" not in text and "attachments" not in text
    cleaned = json.loads(text)
    assert cleaned["cells"][0]["outputs"] == [] and cleaned["cells"][0]["execution_count"] is None
    assert "min_area_ratio = 0.1" in "".join(cleaned["cells"][0]["source"]) and "<address removed>" in text
    assert KEY in source.read_text()  # the original is not touched


def test_a_notebook_loses_a_long_mixed_word_that_nothing_names(tmp_path):
    book = notebook()
    book["cells"][0]["source"] = [f"!wandb login {KEY}\n", "model = 'yolo26n.pt'\n", "name = 'bw_target_v1_sahi_640x640_run2'\n"]
    source, out = tmp_path / "old.ipynb", tmp_path / "clean.ipynb"
    source.write_text(json.dumps(book))
    assert clean_notebook.main([str(source), "--out", str(out)]) == 0
    assert KEY not in out.read_text() and "yolo26n.pt" in out.read_text() and "bw_target_v1_sahi_640x640_run2" in out.read_text()


def test_a_notebook_that_still_looks_like_it_holds_a_secret_is_not_written(tmp_path, capsys):
    book = notebook()
    token = "gh" + "p_" + "a1" * 20
    book["cells"][0]["source"] = [f"clone_with = '{token}'\n"]
    source, out = tmp_path / "old.ipynb", tmp_path / "clean.ipynb"
    source.write_text(json.dumps(book))
    assert clean_notebook.main([str(source), "--out", str(out)]) == 2 and not out.exists()
    said = capsys.readouterr().err
    assert "GitHub token" in said and token not in said
    assert clean_notebook.main([str(source), "--out", str(source)]) == 2 and json.loads(source.read_text()) == book


def test_no_notebook_is_in_the_training_folder():
    assert list((ROOT / "tools" / "training").rglob("*.ipynb")) == []


# --- the download --------------------------------------------------------------------------------------------


def stand_in_roboflow(monkeypatch, behave):
    asked = []

    class Roboflow:
        def __init__(self, api_key):
            asked.append(api_key)

        def workspace(self, name):
            return types.SimpleNamespace(project=lambda project: types.SimpleNamespace(version=lambda number: types.SimpleNamespace(
                download=lambda form, location: (asked.append((name, project, number, form, location)), behave(location)))))  # fmt: skip

    monkeypatch.setitem(sys.modules, "roboflow", types.SimpleNamespace(Roboflow=Roboflow))
    return asked


def test_the_key_comes_from_the_environment_or_colab_and_nowhere_else(monkeypatch):
    monkeypatch.delenv("ROBOFLOW_API_KEY", raising=False)
    monkeypatch.setitem(sys.modules, "google.colab", None)
    with pytest.raises(convert.ConvertError, match="ROBOFLOW_API_KEY"):
        convert.api_key()
    monkeypatch.setitem(sys.modules, "google", types.SimpleNamespace())
    monkeypatch.setitem(sys.modules, "google.colab", types.SimpleNamespace(userdata=types.SimpleNamespace(get=lambda name: f"colab {name}")))
    assert convert.api_key() == "colab ROBOFLOW_API_KEY"
    monkeypatch.setenv("ROBOFLOW_API_KEY", KEY)
    assert convert.api_key() == KEY
    with pytest.raises(SystemExit):
        convert.main(["--api-key", KEY])


def test_the_download_asks_for_coco_and_never_prints_the_key(monkeypatch, tmp_path, capsys):
    monkeypatch.setenv("ROBOFLOW_API_KEY", KEY)
    asked = stand_in_roboflow(monkeypatch, lambda location: print(f"GET https://api.roboflow.com/x?api_key={KEY}"))
    convert.download("team", "kites", 2, tmp_path / "export")
    assert asked == [KEY, ("team", "kites", 2, "coco", str(tmp_path / "export"))]
    said = capsys.readouterr()
    assert "https://api.roboflow.com/x" in said.out and KEY not in said.out + said.err

    def refuse(location):
        raise RuntimeError(f"401 for https://api.roboflow.com/x?api_key={KEY}")

    stand_in_roboflow(monkeypatch, refuse)
    with pytest.raises(convert.ConvertError, match="401") as caught:
        convert.download("team", "kites", 2, tmp_path / "export2")
    assert KEY not in str(caught.value) and caught.value.__cause__ is None and caught.value.__suppress_context__


def test_a_stopped_download_and_its_log_do_not_show_the_key(monkeypatch, tmp_path):
    log = io.StringIO()
    theirs = logging.getLogger("urllib3")
    monkeypatch.setattr(theirs, "handlers", [logging.StreamHandler(log)])
    monkeypatch.setenv("ROBOFLOW_API_KEY", KEY)

    def stopped(location):
        theirs.error("retrying https://api.roboflow.com/x?api_key=%s", KEY)  # a handler made before the download is not a redirected stream
        try:
            raise RuntimeError(f"/x?api_key={KEY}")
        except RuntimeError:
            raise KeyboardInterrupt  # its traceback would print the error it interrupted

    stand_in_roboflow(monkeypatch, stopped)
    with pytest.raises(convert.ConvertError, match="KeyboardInterrupt") as caught:
        convert.download("team", "kites", 2, tmp_path / "export")
    assert KEY not in "".join(traceback.format_exception(caught.value)) and KEY not in log.getvalue()
    theirs.error("logging goes on")
    assert "logging goes on" in log.getvalue()


def test_without_roboflow_installed_it_says_so(monkeypatch, tmp_path):
    monkeypatch.setenv("ROBOFLOW_API_KEY", KEY)
    monkeypatch.setitem(sys.modules, "roboflow", None)
    with pytest.raises(convert.ConvertError, match="roboflow is not installed"):
        convert.download("team", "kites", 2, tmp_path / "export")


# --- the conversion ------------------------------------------------------------------------------------------


def test_the_original_name_is_read_out_of_roboflows():
    assert convert.original_name({"file_name": "img_12_345_jpg.rf.0a1B2c3d.jpg"}) == "img_12_345.jpg"
    assert convert.original_name({"file_name": "img_12_345_JPG.rf.0a1B2c3d.jpg"}) == "img_12_345.JPG"
    assert convert.original_name({"file_name": "x.rf.1.jpg", "extra": {"name": "frame_000001.jpg"}}) == "frame_000001.jpg"
    assert convert.original_name({"file_name": "frame_000001.jpg"}) == "frame_000001.jpg"


METADATA = ["filename", "stamp_sec", "stamp_nanosec", "drone_x", "drone_y", "drone_z", "qx", "qy", "qz", "qw", "home_lat", "home_lon"]


def write_csv(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="") as file:
        csv.writer(file).writerows(rows)


@pytest.fixture(scope="module")
def drive(tmp_path_factory):
    """Three 2026 flights on two days whose frames have the same names (the clock started again each time), and an export of them at 1920 x 1080."""
    root = tmp_path_factory.mktemp("drive")
    exported = root / "export"
    flights = {}
    for number, (flight, day) in enumerate([("f29", "2026-04-09"), ("f30", "2026-04-09"), ("f31", "2026-04-16")]):
        folder = root / "originals" / flight / "images"
        folder.mkdir(parents=True)
        rows = [METADATA]
        for index in range(1, 3):
            frame = ground(100 + 10 * number + index)
            cv2.imwrite(str(folder / f"img_{index}_5.jpg"), frame, [cv2.IMWRITE_JPEG_QUALITY, 90])
            rows.append([f"frame_{index:06d}.jpg", index, 5, 1.0, 2.0, 8.0 + number, 0.0, 0.0, 0.0, 1.0, 40.4, -86.9])
        write_csv(root / "originals" / flight / "telemetry_metadata.csv", rows)
        flights[flight] = {"day": day, "frames": f"{flight}/images", "background": "grass", "telemetry": f"{flight}/telemetry_metadata.csv"}
    records = {"train": [], "valid": []}
    for flight in flights:
        for index in range(1, 3):
            records["valid" if (flight, index) == ("f30", 2) else "train"].append((flight, index))
    for split, members in records.items():
        (exported / split).mkdir(parents=True)
        images, annotations = [], []
        for number, (flight, index) in enumerate(members):
            name = f"img_{index}_5_jpg.rf.{flight}{index}abc.jpg"
            frame = cv2.imread(str(root / "originals" / flight / "images" / f"img_{index}_5.jpg"))
            cv2.imwrite(str(exported / split / name), cv2.resize(frame, (1920, 1080), interpolation=cv2.INTER_AREA))
            images.append({"id": number, "file_name": name, "width": 1920, "height": 1080})
            annotations.append({"id": number, "image_id": number, "category_id": 1, "bbox": [300.0 + number, 200.0, 80.0, 82.0]})
        categories = [{"id": 0, "name": "targets", "supercategory": "none"}, {"id": 1, "name": "kite", "supercategory": "targets"}]
        (exported / split / "_annotations.coco.json").write_text(json.dumps({"info": {"url": f"https://app.example/x?key={KEY}"}, "categories": categories, "images": images, "annotations": annotations}))
    return root, exported, flights


def test_each_frame_gets_its_own_flight_though_the_names_repeat(drive):
    root, exported, flights = drive
    result = convert.convert(exported, root / "originals", flights)
    assert result.unresolved == [] and det_schema.problems(result.master) == []
    images = {image["file_name"]: image for image in result.master["images"]}
    assert set(images) == {f"{flight}/images/img_{index}_5.jpg" for flight in flights for index in (1, 2)}
    assert all(image["flight_id"] == name.split("/")[0] for name, image in images.items())
    assert result.master["flights"] == [{"id": flight, "day": entry["day"]} for flight, entry in flights.items()]
    third = images["f31/images/img_2_5.jpg"]
    assert third["height_m"] == 10.0 and third["pose"] == {"position_enu_m": [1.0, 2.0, 10.0], "orientation_xyzw": [0.0, 0.0, 0.0, 1.0]} and third["capture_ns"] == 2 * 10**9 + 5
    assert third["rectified"] is True and third["source"] == "real" and third["labelled_classes"] == ["marker"] and third["label_status"] == "unreviewed"
    assert KEY not in json.dumps(result.master)


def test_boxes_come_back_to_the_4k_frames_pixels_and_the_class_by_its_name(drive):
    root, exported, flights = drive
    result = convert.convert(exported, root / "originals", flights)
    first = next(image for image in result.master["images"] if image["file_name"] == "f29/images/img_1_5.jpg")
    note = next(note for note in result.master["annotations"] if note["image_id"] == first["id"])
    assert note["bbox"] == [600.0, 400.0, 160.0, 164.0] and det_schema.class_of(note) == "marker"
    assert note["digit"] is None and note["corners"] is None and note["truncated"] is False


def test_the_2026_frames_camera_matrix_is_the_rectified_one(drive):
    """image_grabber remapped every frame (alpha 0) before it was saved: the matrix is the remap's, not the calibration's."""
    root, exported, flights = drive
    K = convert.convert(exported, root / "originals", flights).master["images"][0]["K"]
    raw = np.array([[2334.99647, 0, 1874.05854], [0, 2338.06625, 1032.9926], [0, 0, 1]])
    expected, _roi = cv2.getOptimalNewCameraMatrix(raw, np.array([-0.233303, 0.051830, -0.000329, 0.000262, 0.0]), (3840, 2160), 0, (3840, 2160))
    assert np.allclose(np.array(K).reshape(3, 3), expected, rtol=1e-3) and abs(K[0] - raw[0, 0]) > 20.0


def exported_with(drive, tmp_path, change):
    """A copy of the export's label files, changed, with its pictures where they were."""
    import shutil

    exported = tmp_path / "export"
    shutil.copytree(drive[1], exported)
    path = exported / "train" / "_annotations.coco.json"
    coco = json.loads(path.read_text())
    change(coco, exported / "train")
    path.write_text(json.dumps(coco))
    return exported


def test_a_class_nobody_mapped_stops_it_and_can_be_mapped(drive, tmp_path):
    exported = exported_with(drive, tmp_path, lambda coco, _folder: coco["categories"][1].update(name="bw plate"))
    with pytest.raises(convert.ConvertError, match="bw plate"):
        convert.convert(exported, drive[0] / "originals", drive[2])
    result = convert.convert(exported, drive[0] / "originals", drive[2], class_map={"bw plate": "marker"})
    assert len(result.master["annotations"]) == 6


def test_a_frame_that_cannot_be_placed_is_left_out_and_named(drive, tmp_path):
    def strange(coco, folder):
        cv2.imwrite(str(folder / coco["images"][0]["file_name"]), cv2.resize(ground(999), (1920, 1080)))  # no original looks like it
        coco["images"][1].update(width=640, height=640)
        cv2.imwrite(str(folder / coco["images"][1]["file_name"]), cv2.resize(ground(5), (640, 640)))

    result = convert.convert(exported_with(drive, tmp_path, strange), drive[0] / "originals", drive[2])
    reasons = dict(result.unresolved)
    assert len(result.master["images"]) == 4 and len(reasons) == 2
    assert any("no original" in reason for reason in reasons.values()) and any("full frame" in reason for reason in reasons.values())


def test_a_renamed_frame_is_found_by_its_looks(drive, tmp_path):
    def renamed(coco, folder):
        old = coco["images"][0]["file_name"]
        (folder / old).rename(folder / "photo_jpg.rf.123.jpg")
        coco["images"][0]["file_name"] = "photo_jpg.rf.123.jpg"

    result = convert.convert(exported_with(drive, tmp_path, renamed), drive[0] / "originals", drive[2])
    assert result.unresolved == [] and len(result.master["images"]) == 6
    assert [entry["how"] for entry in result.placed.values()].count("looks alone") == 1 and all(entry["bits"] <= 6 for entry in result.placed.values()) and "1 by looks alone" in result.summary()


def original(flight, name, bits):
    return convert.Original(flight, Path(name), f"{flight}/{name}", bits)


def exported(name):
    return convert.Exported(Path("x.jpg"), name, 1920, 1080)


@pytest.mark.parametrize(
    "originals, flight, how",
    [
        ([original("a", "f1.jpg", 0b11), original("b", "f1.jpg", 0b1111)], "a", "name and looks"),  # 2 bits against 4
        ([original("a", "f1.jpg", 0b11), original("b", "f1.jpg", 0b111)], None, "a and one of b"),  # 2 against 3: too close
        ([original("a", "f1.jpg", 0b111111), original("b", "f7.jpg", 0)], None, "a and one of b"),  # its name in one flight, its looks in another
        ([original("a", "f1.jpg", 0b11), original("a", "f2.jpg", 0b10)], "a", "name and looks"),  # the name settles it within a flight
        ([original("a", "f2.jpg", 0b1), original("a", "f3.jpg", 0b11)], None, "two frames of a"),  # neighbours, and no name to go by
        ([original("a", "f2.jpg", 0b1), original("a", "f3.jpg", 0b111)], "a", "looks alone"),
        ([original("a", "f1.jpg", 0b1111111)], None, "no original"),  # 7 bits
    ],
)
def test_a_flight_is_told_only_when_no_other_frame_is_nearly_as_like(originals, flight, how):
    found, said, _bits = convert.place(exported("f1.jpg"), 0, originals)
    assert (found.flight if found else None) == flight and how in said


def test_two_flights_with_the_same_picture_are_not_guessed_between(drive, tmp_path):
    import shutil

    originals = tmp_path / "originals"
    shutil.copytree(drive[0] / "originals", originals)
    shutil.copyfile(originals / "f29" / "images" / "img_1_5.jpg", originals / "f30" / "images" / "img_1_5.jpg")
    result = convert.convert(drive[1], originals, drive[2])
    assert any("f29" in reason and "f30" in reason for _name, reason in result.unresolved)


def test_a_frame_exported_twice_is_one_master_unless_its_boxes_differ(drive, tmp_path):
    def twice(shift):
        def change(coco, folder):
            first = coco["images"][0]
            name = "img_1_5_jpg.rf.again.jpg"
            (folder / name).write_bytes((folder / first["file_name"]).read_bytes())
            coco["images"].append({**first, "id": 90, "file_name": name})
            coco["annotations"].append({**coco["annotations"][0], "id": 90, "image_id": 90, "bbox": [300.0 + shift, 200.0, 80.0, 82.0]})

        return change

    same = convert.convert(exported_with(drive, tmp_path / "a", twice(0.0)), drive[0] / "originals", drive[2])
    assert len(same.master["images"]) == 6 and same.unresolved == [] and same.repeats == 1
    other = convert.convert(exported_with(drive, tmp_path / "b", twice(200.0)), drive[0] / "originals", drive[2])
    assert len(other.master["images"]) == 5 and "labelled twice" in other.unresolved[0][1]


def test_a_box_at_the_edge_is_marked_cut_and_a_sliver_dropped(drive, tmp_path):
    def edge(coco, _folder):
        coco["annotations"][0]["bbox"] = [0.0, 200.0, 40.0, 80.0]
        coco["annotations"][1]["bbox"] = [0.0, 200.0, 10.0, 80.0]

    result = convert.convert(exported_with(drive, tmp_path, edge), drive[0] / "originals", drive[2])
    cut = [note for note in result.master["annotations"] if note["truncated"]]
    assert len(cut) == 1 and cut[0]["visible_fraction"] == pytest.approx(0.5) and result.slivers == 1 and det_schema.problems(result.master) == []


def test_a_frame_with_a_box_in_its_corner_is_left_out(drive, tmp_path):
    """Half its width and half its height in view looks square: how much of it is in view cannot be told from the box."""
    exported = exported_with(drive, tmp_path, lambda coco, _folder: coco["annotations"][0].update(bbox=[0.0, 0.0, 40.0, 40.0]))
    result = convert.convert(exported, drive[0] / "originals", drive[2])
    assert len(result.master["images"]) == 5 and "corner" in result.unresolved[0][1]


def test_the_data_loggers_own_frames_are_joined_by_name(drive, tmp_path):
    path = tmp_path / "telemetry_metadata.csv"
    write_csv(path, [METADATA, ["frame_000001.jpg", 7, 0, 1.0, 2.0, 9.0, 0.0, 0.0, 0.0, 1.0, 40.4, -86.9]])
    pose, stamp = convert.Telemetry(path).for_frame("frame_000001.jpg", None)
    assert pose["position_enu_m"] == [1.0, 2.0, 9.0] and stamp == 7 * 10**9
    assert convert.Telemetry(path).for_frame("img_7_1.jpg", 7 * 10**9 + 1) == (None, 7 * 10**9 + 1)


@pytest.mark.parametrize("roll, pitch, heading", [(0, 0, 0), (10, 0, 90), (0, 15, 90), (12, -20, 200), (-35, 25, 310)])
def test_the_attitude_is_turned_into_mavros_axes(roll, pitch, heading):
    """Against the rotation matrices themselves: north-east-down and nose-right-down, turned to east-north-up and nose-left-up."""

    def about(axis, degrees):
        c, s = np.cos(np.radians(degrees)), np.sin(np.radians(degrees))
        return np.array({"x": [[1, 0, 0], [0, c, -s], [0, s, c]], "y": [[c, 0, s], [0, 1, 0], [-s, 0, c]], "z": [[c, -s, 0], [s, c, 0], [0, 0, 1]]}[axis])

    expected = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]]) @ about("z", heading) @ about("y", pitch) @ about("x", roll) @ np.diag([1, -1, -1])
    x, y, z, w = convert._quaternion_enu(roll, pitch, heading)
    got = [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]
    assert np.allclose(got, expected, atol=1e-9)


def test_the_flight_controllers_log_gives_height_and_pose_once_the_clocks_offset_is_known(drive, tmp_path):
    header = ["Unix_Timestamp", "Real_World_Time", "Latitude", "Longitude", "Altitude_m", "Roll_deg", "Pitch_deg", "Yaw_deg"]
    rows = [header] + [["1.0", f"2026-04-09 21:15:{second:02d}.000", 40.0 + 1e-5 * second, -86.0, 190.0 + second, 0.0, 0.0, 90.0] for second in range(0, 20)]
    write_csv(drive[0] / "originals" / "f29" / "flight_00000029_telemetry.csv", rows)
    start = convert.utc_seconds("2026-04-09 21:15:00.000")
    log = {**drive[2], "f29": {**drive[2]["f29"], "telemetry": "f29/flight_00000029_telemetry.csv", "clock_offset_s": start + 8.5}}
    image = next(image for image in convert.convert(drive[1], drive[0] / "originals", log).master["images"] if image["file_name"] == "f29/images/img_1_5.jpg")
    assert image["height_m"] == pytest.approx(9.5, abs=1e-3)  # 1 s on the frame's clock is 9.5 s into the log
    east, north, up = image["pose"]["position_enu_m"]
    assert (east, north, up) == pytest.approx((0.0, 9.5e-5 * 111195.0, 9.5), abs=0.02)
    assert image["pose"]["orientation_xyzw"] == pytest.approx([0.0, 0.0, 0.0, 1.0], abs=1e-6)  # nose east: no turn from the ENU axes
    del log["f29"]["clock_offset_s"]
    result = convert.convert(drive[1], drive[0] / "originals", log)
    without = next(image for image in result.master["images"] if image["file_name"] == "f29/images/img_1_5.jpg")
    assert without["height_m"] is None and without["pose"] is None and result.without_pose == 2


def test_the_command_writes_masters_a_dataset_and_det_2027_1(drive, tmp_path, capsys):
    import yaml

    root, exported, flights = drive
    listing = tmp_path / "flights.yaml"
    listing.write_text(yaml.safe_dump({"flights": flights}))
    arguments = ["--export", str(exported), "--originals", str(root / "originals"), "--flights", str(listing), "--out", str(tmp_path / "out"), "--manifests", str(tmp_path / "manifests"), "--drive-folder", "2026/flights"]
    assert convert.main(arguments) == 2 and "reviewed" in capsys.readouterr().err  # nobody has said the labels were looked at
    assert (tmp_path / "out" / "labels.json").is_file() and not (tmp_path / "manifests").exists()
    assert convert.main(arguments + ["--label-status", "reviewed"]) == 0
    manifest = det_manifest.load(tmp_path / "manifests" / "det-2027.1.yaml")
    assert manifest["classes"] == {0: "marker"} and len(manifest["files"]) == 6 and manifest["splits"]["test"]["images"] == 0
    assert cv2.imread(str(next((tmp_path / "out" / "dataset" / "images" / "train").glob("*.png")))).shape == (720, 1280, 3)
    assert "6 frames" in capsys.readouterr().out
    assert len(json.loads((tmp_path / "out" / "conversion.json").read_text())["placed"]) == 6
    everything = "".join(path.read_text() for path in (tmp_path / "manifests" / "det-2027.1.yaml", tmp_path / "out" / "labels.json"))
    assert KEY not in everything and "http" not in everything


def test_the_command_does_not_go_on_with_frames_it_could_not_place(drive, tmp_path, capsys):
    import yaml

    exported = exported_with(drive, tmp_path, lambda coco, folder: cv2.imwrite(str(folder / coco["images"][0]["file_name"]), cv2.resize(ground(999), (1920, 1080))))
    listing = tmp_path / "flights.yaml"
    listing.write_text(yaml.safe_dump({"flights": drive[2]}))
    arguments = ["--export", str(exported), "--originals", str(drive[0] / "originals"), "--flights", str(listing), "--out", str(tmp_path / "out"), "--manifests", str(tmp_path / "manifests"), "--label-status", "reviewed", "--drive-folder", "2026/flights"]
    assert convert.main(arguments) == 2 and "could not be placed" in capsys.readouterr().err
    assert convert.main(arguments + ["--leave-out-unplaced"]) == 0
    assert len(det_manifest.load(tmp_path / "manifests" / "det-2027.1.yaml")["files"]) == 5
