"""The evaluation and the promotion rule (DAT-05), with a stand-in detector that finds coloured squares.

The frames, the flight's log and the registry are made here. The stand-in is
called as Ultralytics' models are; everything else is the flight's own code.
"""

import copy
import json
import math
import os
import subprocess
import sys
import types

import cv2
import numpy as np
import pytest
import yaml
from training_fixtures import ROOT, annotation, ground, image_record, master, square

sys.path[:0] = [str(ROOT / "src" / "argus_localisation" / "test"), str(ROOT / "tools" / "test")]

import build_dataset  # noqa: E402
import build_engine
import det_manifest
import det_metrics
import eval as evaluation  # noqa: A004  (tools/training/eval.py, the spec's name)
import latency
import promote
import registry as registry_tool
from argus_localisation import model_registry
from drone_mission_core import detection_contract as contract

CLASSES = ["marker", "boundary_marker", "bullseye", "green_x", "bucket"]
COLOURS = {"marker": (255, 0, 0), "boundary_marker": (0, 255, 0), "bullseye": (0, 0, 255), "green_x": (255, 255, 0), "bucket": (255, 0, 255)}  # blue, green, red


class ColourModel:
    """Finds squares of the classes' colours, but none smaller than `least` pixels in the picture it is shown."""

    def __init__(self, least=0, classes=CLASSES, as_class=None):
        self.least, self.classes, self.as_class, self.calls = least, classes, as_class or {}, []

    def __call__(self, image, conf, verbose, imgsz=None):
        self.calls.append((image.shape[:2], imgsz))
        boxes = []
        for name, colour in COLOURS.items():
            mask = cv2.inRange(image, tuple(max(0, value - 60) for value in colour), tuple(min(255, value + 60) for value in colour))
            for x, y, w, h, area in cv2.connectedComponentsWithStats(mask)[2][1:]:
                if min(w, h) >= max(self.least, 4):
                    number = self.classes.index(self.as_class.get(name, name))
                    boxes.append(types.SimpleNamespace(xyxy=[(x, y, x + w, y + h)], conf=[0.9], cls=[number]))
        return [types.SimpleNamespace(boxes=boxes)]


def scene(folder, number, flight, objects, height_m=9.0, unlabelled=(), **changes):
    """(the frame's record, its annotations): a frame with a square of each class's colour where `objects` says."""
    frame = ground(number)
    record = image_record(number, flight, height_m=height_m, **changes)
    notes = []
    for index, (class_id, cx, cy, side) in enumerate([*objects, *unlabelled]):
        corners = square(cx, cy, side)
        cv2.fillConvexPoly(frame, np.int32(corners), COLOURS[class_id])
        if index < len(objects):
            notes.append(annotation(100 * number + index, number, CLASSES.index(class_id) + 1, corners))
    path = folder / "masters" / record["file_name"]
    path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(path), frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
    return record, notes


@pytest.fixture(scope="module")
def field(tmp_path_factory):
    """Two training flights and, on another day, two test flights of two frames each."""
    folder = tmp_path_factory.mktemp("eval")
    made = [
        scene(folder, 1, "2027-03-06-f1", [("marker", 900, 700, 150)]),
        scene(folder, 2, "2027-03-06-f2", [("marker", 900, 700, 150)]),
        scene(folder, 3, "2027-03-13-f1", [("marker", 900, 700, 150), ("marker", 2000, 700, 45), ("boundary_marker", 3000, 1500, 300)], height_m=8.0, capture_ns=1_000_100_000_000),  # the stamp of the logged survey's first frame
        scene(folder, 4, "2027-03-13-f1", [("bullseye", 1900, 1100, 900)], height_m=11.0, background="asphalt", unlabelled=[("marker", 600, 600, 150)]),
        scene(folder, 5, "2027-03-13-f2", [("green_x", 1900, 1100, 600), ("bucket", 700, 1500, 90)], height_m=25.0),
        scene(folder, 6, "2027-03-13-f2", [], height_m=11.0),
    ]
    flights = [{"id": flight, "day": flight[:10]} for flight in ("2027-03-06-f1", "2027-03-06-f2", "2027-03-13-f1", "2027-03-13-f2")]
    labels = folder / "labels.json"
    labels.write_text(json.dumps(master([record for record, _notes in made], [note for _record, notes in made for note in notes], flights)))
    build_dataset.build(labels, folder / "masters", folder / "data", "det-2027.2", test_days=["2027-03-13"], manifests=folder / "manifests", drive_folder="det/masters")
    return folder


def registered(tmp_path, field, name="det-a", **changes):
    """A registry with one candidate trained on the field's manifest, and its engine's file."""
    engine = tmp_path / "det-a.engine"
    engine.write_bytes(b"stand-in engine")
    sha = det_manifest.sha256_of(engine)
    entry = {"task": "detect", "status": "candidate", "classes": CLASSES, "marker_classes": "separate", "manifest": {"id": "det-2027.2", "sha256": det_manifest.sha256_of(field / "manifests" / "det-2027.2.yaml")},
             "run": {"id": "run-a", "git_sha": "b" * 40, "config_sha256": "d" * 64}, "versions": {"ultralytics": "8.4.12"}, "weights": {"location": "runs/a/best.pt", "sha256": "e" * 64},
             "onnx": {"location": "runs/a/best.onnx", "sha256": "c" * 64}, "input_shape": [736, 1280], "evaluation": None,
             "engines": [{"file": engine.name, "sha256": sha, "onnx_sha256": "c" * 64, "run": "run-a", "input_shape": [736, 1280], "precision": "fp16", "device": "Jetson Orin Nano", "jetpack": "6.2", "tensorrt": "10.3.0", "power_mode": "MAXN_SUPER"}], **changes}  # fmt: skip
    path = tmp_path / "registry.yaml"
    models = {name: entry}
    if path.exists():
        models = {**yaml.safe_load(path.read_text())["models"], **models}
    path.write_text(yaml.safe_dump({"schema": 1, "models": models}))
    return path, engine


def evaluate(field, tmp_path, model, *more, mode="full", expect=0):
    path, engine = registered(tmp_path, field)
    out = tmp_path / f"{mode}.json"
    arguments = ["--model", "det-a", "--file", str(engine), "--manifest", "det-2027.2", "--split", "test", "--mode", mode, "--images", str(field / "masters"), "--labels", str(field / "labels.json"),
                 "--out", str(out), "--registry", str(path), "--manifests", str(field / "manifests"), *map(str, more)]  # fmt: skip
    assert evaluation.main(arguments, model=model) == expect
    return json.loads(out.read_text()) if expect == 0 else None


# --- scoring -------------------------------------------------------------------------------------------------


def test_every_mode_is_scored_in_the_4k_frames_pixels_against_the_same_labels(field, tmp_path):
    """The small marker is 15 px in the shrunk frame and 45 px in a tile: a model that needs 20 px finds it in tiles only."""
    reports = {mode: evaluate(field, tmp_path, ColourModel(least=20), mode=mode) for mode in ("full", "tiled", "merged")}
    truth = {mode: {name: values["objects"] for name, values in report["classes"].items()} for mode, report in reports.items()}
    assert truth["full"] == truth["tiled"] == truth["merged"] == {"marker": 2, "boundary_marker": 1, "bullseye": 1, "green_x": 1, "bucket": 1}
    assert reports["full"]["classes"]["marker"]["recall"] == 0.5 and reports["merged"]["classes"]["marker"]["recall"] == 1.0 and reports["tiled"]["classes"]["marker"]["recall"] == 1.0
    assert reports["full"]["classes"]["bullseye"]["recall"] == 1.0 and reports["merged"]["classes"]["bullseye"]["recall"] == 1.0  # a tile does not hold it whole; the full frame does
    assert reports["full"]["classes"]["marker"]["ap50"] == pytest.approx(0.5, abs=0.01)  # the false alarm has the same confidence and comes after
    assert reports["full"]["images"] == 4 and reports["full"]["mode"] == "full"


def test_the_detector_is_shown_what_the_flight_node_shows_it(field, tmp_path):
    model = ColourModel()
    evaluate(field, tmp_path, model)
    assert model.calls == [((720, 1280), (736, 1280))] * 4
    tiled = ColourModel()
    evaluate(field, tmp_path, tiled, mode="tiled")
    assert tiled.calls == [((720, 1280), (736, 1280))] * 4 * 16


@pytest.mark.parametrize("mode, looks", [("full", 1), ("tiled", 16), ("merged", 17)])
def test_what_the_frame_and_several_tiles_all_find_is_one_box(mode, looks):
    """A square that lies whole in four tiles: x 853 to 1280 and y 480 to 720 are in two columns and two rows of them."""
    frame = np.full((2160, 3840, 3), 90, dtype=np.uint8)
    cv2.rectangle(frame, (960, 540), (1079, 659), COLOURS["marker"], -1)
    model = ColourModel()
    (box,) = evaluation.predictor(model, CLASSES, "separate", mode)(frame, 10.0, None)
    assert len(model.calls) == looks and (box.cx, box.cy, box.width, box.height) == pytest.approx((1020, 600, 120, 120), abs=3)


def test_false_alarms_are_counted_a_frame_and_by_background(field, tmp_path):
    report = evaluate(field, tmp_path, ColourModel())
    assert report["false_positives"]["per_frame"] == 0.25 and report["false_positives"]["count"] == 1
    assert report["false_positives"]["by_background"] == {"asphalt": {"frames": 1, "count": 1, "per_frame": 1.0}, "grass": {"frames": 3, "count": 0, "per_frame": 0.0}}
    assert report["classes"]["marker"]["precision"] == pytest.approx(2 / 3)


def test_recall_is_given_by_height_and_by_size(field, tmp_path):
    report = evaluate(field, tmp_path, ColourModel(least=20))
    marker = report["classes"]["marker"]
    assert marker["by_height"] == [{"from_m": 7.6, "to_m": 9.1, "objects": 2, "found": 1, "recall": 0.5}]
    assert report["classes"]["green_x"]["by_height"] == [{"from_m": 20.0, "to_m": 30.0, "objects": 1, "found": 1, "recall": 1.0}]
    assert [(band["objects"], band["found"]) for band in marker["by_size"]] == [(1, 0), (1, 1)] and marker["by_size"][0]["to_px"] <= 60


def test_a_class_nobody_looked_for_in_a_frame_is_not_scored_there(field, tmp_path):
    labels = json.loads((field / "labels.json").read_text())
    images = [image for image in labels["images"] if image["flight_id"].startswith("2027-03-13")]
    for image in images:
        image["labelled_classes"] = ["bullseye", "boundary_marker", "green_x", "bucket"]
    notes = [note for note in labels["annotations"] if note["category_id"] != 1]
    score = evaluation.score(evaluation.predictor(ColourModel(), CLASSES, "separate", "full"), images, notes, field / "masters", CLASSES)
    assert score["classes"]["marker"]["objects"] == 0 and score["false_positives"]["count"] == 0 and score["not_looked_for"] == {"marker": 4}


def test_a_merged_marker_class_is_split_by_its_size_on_the_ground(field, tmp_path):
    """150 px at 8 m is 0.52 m and 300 px is 1.04 m through this camera: over 0.9 m is a boundary marker."""
    names = ["marker", "bullseye", "green_x", "bucket"]
    model = ColourModel(classes=names, as_class={"boundary_marker": "marker"})
    path, engine = registered(tmp_path, field, classes=names, marker_classes="merged")
    out = tmp_path / "m.json"
    assert evaluation.main(["--model", "det-a", "--file", str(engine), "--manifest", "det-2027.2", "--images", str(field / "masters"), "--labels", str(field / "labels.json"), "--out", str(out),
                            "--registry", str(path), "--manifests", str(field / "manifests")], model=model) == 0  # fmt: skip
    report = json.loads(out.read_text())
    assert report["classes"]["boundary_marker"]["recall"] == 1.0 and report["classes"]["marker"]["recall"] == 1.0 and report["marker_mix_ups"] == {"marker_as_boundary_marker": 0, "boundary_marker_as_marker": 0}
    assert evaluation.split_by_size(contract.Detection("marker", 0.9, 0, 0, 230, 230), 9.0, [2300.0, 0, 0, 0, 2300.0, 0, 0, 0, 1]).class_id == "marker"  # 0.9 m
    assert evaluation.split_by_size(contract.Detection("marker", 0.9, 0, 0, 231, 231), 9.0, [2300.0, 0, 0, 0, 2300.0, 0, 0, 0, 1]).class_id == "boundary_marker"


def test_markers_taken_for_the_other_kind_are_counted(field, tmp_path):
    report = evaluate(field, tmp_path, ColourModel(as_class={"boundary_marker": "marker"}))
    assert report["marker_mix_ups"] == {"marker_as_boundary_marker": 0, "boundary_marker_as_marker": 1} and report["classes"]["boundary_marker"]["recall"] == 0.0


# --- what is refused -----------------------------------------------------------------------------------------


def test_what_is_not_the_manifests_or_the_models_is_refused(field, tmp_path, capsys):
    path, engine = registered(tmp_path, field)
    base = {"--model": "det-a", "--file": engine, "--manifest": "det-2027.2", "--images": field / "masters", "--labels": field / "labels.json", "--out": tmp_path / "o.json", "--registry": path, "--manifests": field / "manifests"}

    def refused(words, **changes):
        arguments = {**base, **{f"--{key}": value for key, value in changes.items()}}
        assert evaluation.main([str(item) for pair in arguments.items() for item in pair], model=ColourModel()) == 2
        assert words in capsys.readouterr().err and not (tmp_path / "o.json").exists()

    stranger = tmp_path / "x.engine"
    stranger.write_bytes(b"x")
    refused("not a file of det-a", file=stranger)
    refused("det-b", model="det-b")
    refused("det-2027.9", manifest="det-2027.9")
    changed = tmp_path / "labels.json"
    changed.write_text((field / "labels.json").read_text() + " ")
    refused("labels", labels=changed)
    refused("is not there", images=tmp_path)


def test_a_model_is_not_tested_on_a_flight_it_was_trained_on(field, tmp_path, capsys):
    """The same frames under a new manifest whose test day is the first one's training day."""
    if not (field / "manifests" / "det-2027.3.yaml").exists():
        build_dataset.build(field / "labels.json", field / "masters", field / "data3", "det-2027.3", test_days=["2027-03-06"], manifests=field / "manifests", drive_folder="det/masters")
    path, engine = registered(tmp_path, field)
    arguments = ["--model", "det-a", "--file", str(engine), "--manifest", "det-2027.3", "--images", str(field / "masters"), "--labels", str(field / "labels.json"), "--out", str(tmp_path / "o.json"), "--registry", str(path), "--manifests", str(field / "manifests")]
    assert evaluation.main(arguments, model=ColourModel()) == 2
    said = capsys.readouterr().err
    assert "trained on" in said and "2027-03-06-f1" in said


def test_a_training_frame_under_another_flights_name_is_still_a_training_frame(field, tmp_path, capsys):
    """The flights' names are only names: the frames themselves are compared as well."""
    folder = tmp_path / "renamed"
    labels = json.loads((field / "labels.json").read_text())
    for flight in labels["flights"]:
        flight["id"] = "again-" + flight["id"]
    for image in labels["images"]:
        old, image["flight_id"] = image["file_name"], "again-" + image["flight_id"]
        image["file_name"] = "again-" + old
        (folder / image["file_name"]).parent.mkdir(parents=True, exist_ok=True)
        (folder / image["file_name"]).write_bytes((field / "masters" / old).read_bytes())
    (tmp_path / "labels.json").write_text(json.dumps(labels))
    manifests = tmp_path / "manifests"
    manifests.mkdir()
    (manifests / "det-2027.2.yaml").write_bytes((field / "manifests" / "det-2027.2.yaml").read_bytes())
    build_dataset.build(tmp_path / "labels.json", folder, tmp_path / "data", "det-2027.4", test_days=["2027-03-06"], manifests=manifests, drive_folder="det/again")
    path, engine = registered(tmp_path, field)
    arguments = ["--model", "det-a", "--file", str(engine), "--manifest", "det-2027.4", "--images", str(folder), "--labels", str(tmp_path / "labels.json"), "--out", str(tmp_path / "o.json"), "--registry", str(path), "--manifests", str(manifests)]
    assert evaluation.main(arguments, model=ColourModel()) == 2 and "2 of the frames" in capsys.readouterr().err


# --- the mission level ---------------------------------------------------------------------------------------


@pytest.fixture(scope="module")
def survey(tmp_path_factory):
    """A logged survey over three plates (test_second_pass.py's), and where they truly are."""
    import test_second_pass as made
    from argus_localisation import judges_list
    from argus_localisation import second_pass as sp
    from drone_mission_core.frame_projection import load_camera

    root = tmp_path_factory.mktemp("logs")
    folder = made.survey(root / "f1", *load_camera("sim_delivery", "sim_iris_downcam"))
    origin = (34.175, -118.4825)
    sp.save_live_tracks(folder / sp.LIVE_TRACKS_NAME, [], origin)
    places = [(4.0, 0.5), (12.0, -1.0), (20.0, 1.5), (40.0, 0.0)]  # the last was laid and never flown over
    markers = [dict(zip(("latitude", "longitude"), judges_list.local_to_latlon(east + 0.3, north, *origin)), digit=digit) for digit, (east, north) in enumerate(places)]
    truth = root / "truth.yaml"
    truth.write_text(yaml.safe_dump({"camera_mode": "sim_delivery", "airframe": "sim_iris_downcam", "flights": {"2027-03-13-f1": {"folder": "f1", "markers": markers}}}))
    return truth, made


def test_the_mission_is_scored_on_the_flights_own_replay(survey):
    import det_mission

    truth, made = survey
    result = det_mission.evaluate(truth, made.PlateDetector(), "full")
    assert result["markers"] == 4 and result["seen_in_3_frames"] == 3 and result["seen_fraction"] == 0.75 and result["false_markers"] == 0
    assert result["position_error_m"]["median"] == pytest.approx(0.3, abs=0.1) and result["position_error_m"]["rms_less_common_offset"] < 0.1  # every truth is 0.3 m east
    assert result["digits"] is None  # no digit model was given: not measured, and not zero
    merged = det_mission.evaluate(truth, made.PlateDetector(), "merged")
    assert merged["seen_in_3_frames"] == 3 and merged["mode"] == "merged" and merged["flights"] == ["2027-03-13-f1"]


class SeesMoreInTiles:
    """The plates' stand-in, blind to the shrunk frame (1280 wide; this camera's own is 640)."""

    name = "sees more in tiles"

    def __init__(self, made):
        self.plates = made.PlateDetector()

    def detect(self, image, stamp_ns):
        return self.plates.detect(image, stamp_ns) if image.shape[1] == 640 else []


def test_the_second_pass_changes_the_list_it_is_merged_into(survey, monkeypatch):
    import det_mission
    from argus_localisation import second_pass

    truth, made = survey
    results = {mode: det_mission.evaluate(truth, SeesMoreInTiles(made), mode) for mode in ("full", "tiled", "merged")}
    assert [results[mode]["seen_in_3_frames"] for mode in ("full", "tiled", "merged")] == [0, 3, 3]
    monkeypatch.setattr(det_mission, "_replay", lambda folder, camera, mount, detector, digits, settings, tiled, mode: [made.track(1, 4.3, 0.5)] if not tiled else [made.track(1, 12.3, -1.0), made.track(2, 20.3, 1.5)])
    lists = {mode: det_mission.evaluate(truth, None, mode) for mode in ("full", "tiled", "merged")}
    assert [lists[mode]["found"] for mode in ("full", "tiled", "merged")] == [1, 2, 3] and second_pass.MERGE_GATE_M < 8
    assert results["merged"]["logs"].keys() == {"2027-03-13-f1"} and len(results["merged"]["truth_sha256"]) == 64


def test_a_digit_model_reads_the_logged_frames_and_its_vote_is_scored(tmp_path, monkeypatch):
    """One marker with a 7 under a hovering camera, read by the template classifier: right when a 7 was laid there, wrong when a 2 was."""
    import det_mission
    import synth_targets
    import test_second_pass_tool as plates
    from argus_localisation import digit_reader, judges_list
    from argus_localisation import second_pass as sp
    from drone_mission_core.frame_projection import load_camera

    camera, _mount = load_camera("sim_survey", "sim_iris_downcam")
    options = synth_targets.RenderOptions(width=camera.width, height=camera.height, mpp=0.0045, rotation_deg=25.0, background="noise", supersample=2)
    picture, _drawn = synth_targets.render(synth_targets.SurveyMarker(digit=7), options, seed=3)
    folder, second = tmp_path / "f1", 1_000_000_000
    folder.mkdir()
    record, index = sp.FlightRecord(folder), []
    for tick in range(40):
        stamp = 2000 * second + tick * second // 30
        record.pose(stamp, (5.0, 3.0, 0.0045 * camera.fx), (0.0, 0.0, 0.0, 1.0))
        record.velocity(stamp, (0.0, 0.0, 0.0))
        if tick % 6 == 3:
            cv2.imwrite(str(folder / f"frame_{len(index):06d}.png"), picture)
            index.append(json.dumps({"seq": len(index), "capture_ns": stamp, "mode": "sim_survey", "file": f"frame_{len(index):06d}.png", "width": camera.width, "height": camera.height}))
    record.close(wait_s=10.0)
    (folder / sp.INDEX_NAME).write_text("\n".join(index) + "\n")
    origin = (34.175, -118.4825)
    sp.save_live_tracks(folder / sp.LIVE_TRACKS_NAME, [], origin)
    monkeypatch.setattr(digit_reader, "load_onnx", lambda path: digit_reader.TemplateDigitClassifier())
    latitude, longitude = judges_list.local_to_latlon(5.0, 3.0, *origin)
    for laid, digits in ((7, {"right": 1, "wrong": 0, "unread": 0}), (2, {"right": 0, "wrong": 1, "unread": 0})):
        truth = tmp_path / "truth.yaml"
        truth.write_text(yaml.safe_dump({"camera_mode": "sim_survey", "airframe": "sim_iris_downcam", "flights": {"f1": {"folder": "f1", "markers": [{"latitude": latitude, "longitude": longitude, "digit": laid}]}}}))
        assert det_mission.evaluate(truth, plates.PlateBoxer(), "full", "digits.onnx")["digits"] == digits
    assert det_mission.evaluate(truth, plates.PlateBoxer(), "full")["digits"] is None


def test_digits_are_scored_after_the_vote():
    import det_mission

    def track(number, east, digit, sightings=5, **changes):
        return types.SimpleNamespace(**{"track_id": number, "class_id": "marker", "state": 1, "reported_east_m": east, "reported_north_m": 0.0, "sightings": sightings, "outside": False, "digit": digit, **changes})

    truths = [(0.0, 0.0, 3), (10.0, 0.0, 6), (20.0, 0.0, 8), (30.0, 0.0, 1)]
    result = det_mission.score([track(1, 0.1, 3), track(2, 10.1, 9), track(3, 20.1, -1), track(4, 30.1, 1, sightings=2), track(5, 50.0, 4), track(6, 70.0, 4, outside=True)], truths, digits_read=True)
    assert result["digits"] == {"right": 2, "wrong": 1, "unread": 1} and result["seen_in_3_frames"] == 3 and result["false_markers"] == 1 and result["markers"] == 4


def test_the_evaluation_takes_the_mission_in_and_only_on_test_flights(field, tmp_path, survey, capsys):
    truth, made = survey

    class Both(ColourModel):
        """The plates of the logged survey are white on grey: boxed as markers there, by the survey's own stand-in."""

        def __call__(self, image, conf, verbose, imgsz=None):
            if image.shape[0] == 720 and image.max() > 0 and not self.survey:
                return super().__call__(image, conf, verbose, imgsz)
            boxes = [types.SimpleNamespace(xyxy=[(d.cx - d.width / 2, d.cy - d.height / 2, d.cx + d.width / 2, d.cy + d.height / 2)], conf=[d.score], cls=[0]) for d in made.PlateDetector().detect(image, 0)]
            return [types.SimpleNamespace(boxes=boxes)]

        survey = False

    model = Both()
    model.survey = True
    report = evaluate(field, tmp_path, model, "--flights", truth)
    assert report["mission"]["seen_in_3_frames"] == 3 and report["mission"]["flights"] == ["2027-03-13-f1"]
    merged = evaluate(field, tmp_path, model, "--flights", truth, mode="merged")
    assert merged["mission"]["mode"] == "merged" and merged["mode"] == "merged"
    other = tmp_path / "truth.yaml"
    body = yaml.safe_load(truth.read_text())
    body["flights"] = {"2027-03-06-f1": {**body["flights"]["2027-03-13-f1"], "folder": str(truth.parent / "f1")}}
    other.write_text(yaml.safe_dump(body))
    evaluate(field, tmp_path, model, "--flights", other, expect=2)
    assert "not a test flight" in capsys.readouterr().err
    # A log that holds none of the flight's own labelled frames is another flight's, whatever it is called.
    body["flights"] = {"2027-03-13-f2": next(iter(body["flights"].values()))}
    other.write_text(yaml.safe_dump(body))
    evaluate(field, tmp_path, model, "--flights", other, expect=2)
    assert "none of the labelled frames" in capsys.readouterr().err


def test_the_model_is_loaded_by_the_pinned_ultralytics_and_an_engine_on_its_own_tensorrt(field, tmp_path, monkeypatch, capsys):
    path, engine = registered(tmp_path, field)
    loaded = []

    def yolo(file, task=None):
        loaded.append((file, task))
        return ColourModel()

    monkeypatch.setitem(sys.modules, "ultralytics", types.SimpleNamespace(YOLO=yolo, __version__="8.4.12"))
    monkeypatch.setitem(sys.modules, "tensorrt", types.SimpleNamespace(__version__="10.3.0"))
    assert evaluate(field, tmp_path, None)["classes"]["green_x"]["recall"] == 1.0 and loaded == [(str(engine), "detect")]
    monkeypatch.setitem(sys.modules, "tensorrt", types.SimpleNamespace(__version__="10.7.0"))
    evaluate(field, tmp_path, None, expect=2)
    assert "10.7.0" in capsys.readouterr().err
    monkeypatch.setitem(sys.modules, "tensorrt", types.SimpleNamespace(__version__="10.3.0"))
    monkeypatch.setitem(sys.modules, "ultralytics", types.SimpleNamespace(YOLO=yolo, __version__="8.5.0"))
    evaluate(field, tmp_path, None, expect=2)
    assert "8.4.12" in capsys.readouterr().err and len(loaded) == 1


# --- latency -------------------------------------------------------------------------------------------------


def test_the_latency_report_says_what_was_timed_and_on_what(field, tmp_path, monkeypatch, capsys):
    path, engine = registered(tmp_path, field)
    monkeypatch.setattr(build_engine, "machine", lambda: {"device": "Jetson Orin Nano", "jetpack": "6.2", "tensorrt": "10.3.0", "power_mode": "15W"})
    # Each frame reads the clock three times: 2 ms to shrink, then the detector: 500 ms while it warms up, then 1, 2, ... 300 ms.
    steps = [step for number in range(latency.WARM_UP + latency.FRAMES) for step in (0.0, 0.002, 0.5 if number < latency.WARM_UP else 0.001 * (number - latency.WARM_UP + 1))]
    ticks = iter(np.cumsum(steps))
    arguments = ["--model", "det-a", "--file", str(engine), "--images", str(field / "masters"), "--out", str(tmp_path / "latency.json"), "--registry", str(path)]
    model = ColourModel()
    assert latency.main(arguments, model=model, clock=lambda: float(next(ticks))) == 0
    report = json.loads((tmp_path / "latency.json").read_text())
    assert report["frames"] == latency.FRAMES and len(model.calls) == latency.FRAMES + latency.WARM_UP and report["detect_ms"] == {"p50": pytest.approx(150.5), "p95": pytest.approx(285.05)} and report["shrink_ms"]["p95"] == pytest.approx(2.0)
    assert report["power_mode"] == "15W" and report["precision"] == "fp16" and report["input_shape"] == [736, 1280] and report["engine_sha256"] == det_manifest.sha256_of(engine)
    monkeypatch.setattr(build_engine, "machine", lambda: {"device": "Jetson Orin Nano", "jetpack": "6.2", "tensorrt": "8.6.2", "power_mode": "15W"})
    assert latency.main(arguments, model=model) == 2 and "TensorRT" in capsys.readouterr().err


# --- the promotion rule --------------------------------------------------------------------------------------


def bands(per_band, found=None):
    found = per_band if found is None else found
    edges = [7.6, 9.1, 10.7, 12.2, 15.2, 20.0, 30.0]
    return [{"from_m": low, "to_m": high, "objects": per_band, "found": found, "recall": found / per_band} for low, high in zip(edges, edges[1:])]


@pytest.fixture
def case(field, tmp_path):
    """A candidate with everything the rule asks for, just good enough."""
    path, engine = registered(tmp_path, field)
    entry = model_registry.load(path)["models"]["det-a"]
    sha = entry["engines"][0]["sha256"]
    classes = {name: {"objects": 600, "recall": 1.0, "ap50": 0.99, "precision": 0.99, "by_height": bands(100), "by_size": []} for name in CLASSES}
    classes["marker"]["by_height"] = bands(100, 95)
    evidence = {
        "evaluation": {"kind": "evaluation", "model": {"id": "det-a", "weights_sha256": entry["weights"]["sha256"], "file_sha256": sha}, "manifest": dict(entry["manifest"]), "split": "test", "mode": "full", "images": 400, "confidence": 0.25, "iou": 0.5,
                       "classes": classes, "false_positives": {"per_frame": 0.05, "count": 20, "by_background": {}}, "not_looked_for": {},
                       "mission": {"flights": ["f"], "markers": 10, "seen_fraction": 1.0, "position_error_m": {"median": 0.1}, "digits": None}},
        "latency": {"kind": "latency", "engine_sha256": sha, "frames": 300, "detect_ms": {"p50": 30.0, "p95": 50.0}, "power_mode": "MAXN_SUPER", "precision": "fp16", "input_shape": [736, 1280]},
        "parity": {"kind": "parity", "engine_sha256": sha, "weights_sha256": entry["weights"]["sha256"], "images": 300, "loss": 0.004, "passed": True},
    }  # fmt: skip
    return types.SimpleNamespace(path=path, entry=entry, evidence=evidence, tmp=tmp_path, field=field)


def judged(case, change=None):
    evidence = copy.deepcopy(case.evidence)
    if change:
        change(evidence)
    return promote.judge("det-a", case.entry, evidence["evaluation"], evidence["latency"], evidence["parity"], case.field / "manifests")


def test_a_model_that_meets_the_rule_with_all_its_evidence_may_be_promoted(case):
    verdict = judged(case)
    assert verdict.missing == [] and verdict.failed == [] and verdict.may_promote and len(verdict.met) == 5
    assert any("digit" in note for note in verdict.notes)  # not measured, said, and not in the way


@pytest.mark.parametrize(
    "change, words",
    [
        (lambda e: e["evaluation"]["classes"]["marker"].update(by_height=bands(100, 94)), "marker recall 0.940"),
        (lambda e: e["evaluation"]["false_positives"].update(per_frame=0.0525, count=21), "false positives"),
        (lambda e: e["evaluation"]["classes"]["bullseye"].update(by_height=bands(1000, 989)), "bullseye recall 0.989"),
        (lambda e: e["evaluation"]["classes"]["green_x"].update(by_height=bands(1000, 989)), "green_x recall 0.989"),
        (lambda e: e["latency"]["detect_ms"].update(p95=50.1), "50.1 ms"),
        (lambda e: e["parity"].update(passed=False, loss=0.02), "parity"),
    ],
)
def test_each_line_of_the_rule_can_fail_a_model(case, change, words):
    verdict = judged(case, change)
    assert verdict.missing == [] and len(verdict.failed) == 1 and words in verdict.failed[0] and not verdict.may_promote


def test_a_height_that_fails_is_not_made_up_for_by_the_others(case):
    def change(evidence):
        evidence["evaluation"]["classes"]["marker"]["by_height"] = [{**band, "objects": 1000, "found": 1000} for band in bands(1000)[:2]] + bands(30, 0)[2:]

    verdict = judged(case, change)
    assert verdict.missing == [] and len(verdict.failed) == 1 and "marker recall 0.000 at 10.7 to 12.2 m" in verdict.failed[0]


def few(name, start, count=5):
    def change(evidence):
        for band in evidence["evaluation"]["classes"][name]["by_height"]:
            if band["from_m"] == start:
                band.update(objects=count, found=count, recall=1.0)

    return change


@pytest.mark.parametrize(
    "change, words",
    [
        (lambda e: e.update(evaluation=None), "evaluation"),
        (lambda e: e.update(latency=None), "latency"),
        (lambda e: e.update(parity=None), "parity"),
        (lambda e: e["evaluation"].update(split="val"), "test split"),
        (lambda e: e["evaluation"].update(mode="merged"), "full"),
        (lambda e: e["evaluation"]["model"].update(id="det-b"), "another model"),
        (lambda e: e["evaluation"]["model"].update(file_sha256="0" * 64), "another model"),
        (lambda e: e["evaluation"]["classes"].pop("green_x"), "green_x"),
        (few("marker", 10.7), "marker.*10.7 to 12.2 m"),
        (few("marker", 7.6), "marker.*7.6 to 9.1 m"),
        (few("bullseye", 7.6), "bullseye.*7.6 to 9.1 m"),
        (few("bullseye", 20.0), "bullseye.*20 to 30 m"),
        (few("green_x", 7.6), "green_x.*7.6 to 9.1 m"),
        (few("green_x", 20.0), "green_x.*20 to 30 m"),
        (lambda e: e["evaluation"].update(images=99, false_positives={"per_frame": 0.0, "count": 0, "by_background": {}}), "99 test frames"),
        (lambda e: e["evaluation"].update(not_looked_for={"green_x": 3}), "nobody looked for green_x"),
        (lambda e: e["evaluation"].update(mission=None), "mission"),
        (lambda e: e["evaluation"]["mission"].update(position_error_m=None), "position"),
        (lambda e: e["latency"].update(engine_sha256="0" * 64), "latency.*another engine"),
        (lambda e: e["latency"].update(power_mode="unknown"), "power mode"),
        (lambda e: e["latency"].update(input_shape=[1280, 1280]), "736 x 1280"),
        (lambda e: e["latency"].update(precision="fp32"), "fp16"),
        (lambda e: e["latency"].update(frames=20), "20 frames"),
        (lambda e: e["parity"].update(engine_sha256="0" * 64), "parity.*another engine"),
        (lambda e: e["parity"].update(images=100), "100 pictures"),
        (lambda e: e["evaluation"]["model"].update(file_sha256="e" * 64), "of the weights"),  # the engine flies, not the weights
        (lambda e: e["evaluation"]["mission"].update(markers=9), "10 laid markers"),
        (lambda e: e["evaluation"]["mission"].update(seen_fraction=None), "seen in 3 frames"),
        (lambda e: e["evaluation"].update(confidence=0.05), "confidence 0.25"),
        (lambda e: e["evaluation"].update(iou=0.3), "IoU 0.5"),
        (lambda e: e["evaluation"]["false_positives"].update(count=40), "do not agree"),
        (lambda e: e["evaluation"]["classes"]["marker"].update(by_height=bands(100, 101)), "do not agree"),
        (lambda e: e["latency"]["detect_ms"].update(p95=-1.0), "do not agree"),
        (lambda e: e["latency"]["detect_ms"].update(p95=float("nan")), "do not agree"),
        (lambda e: e["evaluation"]["manifest"].update(sha256="0" * 64), "manifest"),
        (lambda e: e["evaluation"]["manifest"].update(id="det-2027.9"), "manifest"),
    ],
)
def test_partial_evidence_is_no_promotion_and_what_is_missing_is_named(case, change, words):
    import re

    verdict = judged(case, change)
    assert not verdict.may_promote and any(re.search(words, item) for item in verdict.missing), verdict.missing


def test_enough_in_each_band_can_still_be_too_few_in_all(case):
    verdict = judged(case, lambda e: e["evaluation"]["classes"]["marker"].update(by_height=bands(30)))
    assert len(verdict.missing) == 1 and "100 objects" in verdict.missing[0] and "there are 90" in verdict.missing[0]


def test_the_engine_that_was_timed_is_the_one_whose_parity_was_checked(case):
    other = {**case.entry["engines"][0], "file": "other.engine", "sha256": "9" * 64}
    case.entry["engines"].append(other)
    verdict = judged(case, lambda e: e["parity"].update(engine_sha256=other["sha256"]))
    assert not verdict.may_promote and len(verdict.missing) == 1 and "timed engine" in verdict.missing[0]
    verdict = judged(case, lambda e: e["evaluation"]["model"].update(file_sha256=other["sha256"]))
    assert not verdict.may_promote and len(verdict.missing) == 1 and "timed engine" in verdict.missing[0]


def test_everything_missing_is_listed_at_once(case):
    verdict = promote.judge("det-a", case.entry, None, None, None, case.field / "manifests")
    assert len(verdict.missing) == 3 and not verdict.may_promote

    def several(evidence):
        evidence["latency"] = None
        evidence["evaluation"]["classes"].pop("bullseye")
        evidence["evaluation"]["mission"] = None
        few("marker", 7.6)(evidence)

    verdict = judged(case, several)
    assert len(verdict.missing) == 4


def test_a_report_that_is_not_whole_is_missing_evidence_and_not_a_crash(case):
    for broken in ({"kind": "evaluation"}, {"kind": "latency"}, {}, {"kind": "evaluation", "classes": {"marker": {}}}):
        verdict = promote.judge("det-a", case.entry, broken, broken, broken, case.field / "manifests")
        assert not verdict.may_promote and len(verdict.missing) >= 3


def test_a_model_the_aircraft_cannot_use_is_not_promoted(case):
    entry = {**case.entry, "marker_classes": "merged"}
    verdict = promote.judge("det-a", entry, case.evidence["evaluation"], case.evidence["latency"], case.evidence["parity"], case.field / "manifests")
    assert not verdict.may_promote and any("merged" in item for item in verdict.missing)


def run_promote(case, *more, evidence=("evaluation", "latency", "parity")):
    arguments = ["--id", "det-a", "--registry", str(case.path), "--report", str(case.tmp / "report.md"), "--manifests", str(case.field / "manifests")]
    for name in evidence:
        path = case.tmp / f"{name}-evidence.json"
        path.write_text(json.dumps(case.evidence[name]))
        arguments += [f"--{name}", str(path)]
    return promote.main([*arguments, *more])


def test_the_command_promotes_writes_the_report_and_steps_the_last_one_down(case, capsys):
    registered(case.tmp, case.field, name="det-old", status="promoted", evaluation={"report": "docs/results/old.md", "sha256": "f" * 64, "engine_sha256": case.entry["engines"][0]["sha256"]})
    assert run_promote(case, "--check-only") == 0 and model_registry.load(case.path)["models"]["det-a"]["status"] == "candidate"
    assert run_promote(case) == 0
    models = model_registry.load(case.path)["models"]
    assert models["det-a"]["status"] == "promoted" and models["det-old"]["status"] == "candidate"
    assert models["det-a"]["evaluation"]["engine_sha256"] == case.entry["engines"][0]["sha256"] and models["det-a"]["evaluation"]["report"] == "report.md"
    assert models["det-a"]["evaluation"]["sha256"] == det_manifest.sha256_of(case.tmp / "report.md")
    text = (case.tmp / "report.md").read_text()
    assert "| marker | 7.6 to 9.1 m | 95 of 100 | 0.950 |" in text and "0.950" in text and "50.0 ms" in text and "promote.py" in text and det_manifest.sha256_of(case.tmp / "latency-evidence.json") in text and "MAXN_SUPER" in text


def test_a_models_other_engines_are_named_as_not_covered(case):
    case.entry["engines"].append({**case.entry["engines"][0], "file": "jetson-two.engine", "sha256": "9" * 64})
    verdict = judged(case)
    assert verdict.may_promote and any("jetson-two.engine" in note and "not covered" in note for note in verdict.notes)


def test_the_command_refuses_partial_evidence_and_leaves_the_registry_alone(case, capsys):
    before = case.path.read_text()
    assert run_promote(case, evidence=("evaluation",)) == 2
    said = capsys.readouterr().err
    assert "missing" in said and "latency" in said and "parity" in said and "NOT PROMOTED" in said
    case.evidence["evaluation"]["false_positives"].update(per_frame=0.4, count=160)
    assert run_promote(case) == 1 and "0.4" in capsys.readouterr().err
    assert case.path.read_text() == before and not (case.tmp / "report.md").exists()


def test_a_real_evaluation_of_a_few_frames_is_refused_as_partial(field, tmp_path, capsys):
    """From eval.py's own report to promote.py: the four test frames are far from enough, and it says what else is needed."""
    evaluate(field, tmp_path, ColourModel())
    assert promote.main(["--id", "det-a", "--registry", str(tmp_path / "registry.yaml"), "--evaluation", str(tmp_path / "full.json"), "--report", str(tmp_path / "r.md"), "--manifests", str(field / "manifests")]) == 2
    said = capsys.readouterr().err
    for words in ("4 test frames", "marker", "bullseye", "green_x", "mission", "latency", "parity"):
        assert words in said
    assert model_registry.load(tmp_path / "registry.yaml")["models"]["det-a"]["status"] == "candidate"


# --- the commands --------------------------------------------------------------------------------------------


@pytest.mark.parametrize("name", sorted(path.stem for path in (ROOT / "tools" / "training").glob("*.py") if "def main(" in path.read_text()))
def test_every_command_starts_by_itself(name):
    """As a person runs it: a new Python with nothing on its path. The tests' own path would hide an import that fails there."""
    environment = {key: value for key, value in os.environ.items() if key != "PYTHONPATH"}
    done = subprocess.run([sys.executable, str(ROOT / "tools" / "training" / f"{name}.py"), "--help"], capture_output=True, text=True, env=environment, cwd=ROOT.parent)
    assert done.returncode == 0 and "usage" in done.stdout, done.stderr


# --- comparing -----------------------------------------------------------------------------------------------


def test_reports_are_laid_side_by_side_only_when_they_are_of_the_same_test(field, tmp_path, capsys):
    for mode in ("full", "merged"):
        evaluate(field, tmp_path, ColourModel(least=20), mode=mode)
    capsys.readouterr()
    assert evaluation.main(["--compare", str(tmp_path / "full.json"), str(tmp_path / "merged.json")]) == 0
    said = capsys.readouterr().out
    assert "marker" in said and "0.500" in said and "1.000" in said and "merged" in said
    # The list level: the same flights, held to the same laid markers, or not side by side at all.
    for name, seen, flights in (("full", 0.5, ["a"]), ("merged", 0.9, ["a"]), ("other", 0.9, ["b"])):
        report = json.loads((tmp_path / ("merged.json" if name == "other" else f"{name}.json")).read_text())
        report["mission"] = {"flights": flights, "truth_sha256": "7" * 64, "seen_fraction": seen, "false_markers": 2, "digits": {"right": 8}, "position_error_m": {"median": 0.31}}
        (tmp_path / f"{name}.json").write_text(json.dumps(report))
    assert evaluation.main(["--compare", str(tmp_path / "full.json"), str(tmp_path / "merged.json")]) == 0
    said = capsys.readouterr().out
    assert [line.split()[-2:] for line in said.splitlines() if "3 frames" in line or "position" in line] == [["0.500", "0.900"], ["0.310", "0.310"]]
    assert evaluation.main(["--compare", str(tmp_path / "full.json"), str(tmp_path / "other.json")]) == 2 and "same flights" in capsys.readouterr().err
    other = json.loads((tmp_path / "merged.json").read_text())
    other["manifest"]["sha256"] = "0" * 64
    (tmp_path / "merged.json").write_text(json.dumps(other))
    assert evaluation.main(["--compare", str(tmp_path / "full.json"), str(tmp_path / "merged.json")]) == 2 and "same test" in capsys.readouterr().err
    assert math.isclose(det_metrics.IOU, 0.5) and registry_tool.REGISTRY.name == "registry.yaml"
