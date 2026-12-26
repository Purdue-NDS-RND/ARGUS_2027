"""Training, export, the engine's build and the parity check (DAT-03), with stand-ins for Ultralytics, torch, ONNX and TensorRT.

No model is trained, downloaded, exported or built here: the stand-ins
record what they were asked and write a few bytes where a file would be.
"""

import json
import shutil
import subprocess
import sys
import types
from pathlib import Path

import numpy as np
import pytest
import yaml
from training_fixtures import ROOT, small_dataset

import build_dataset  # noqa: E402
import build_engine
import det_manifest
import det_metrics
import export
import parity
import train
from drone_mission_core import detection_contract as contract

CONFIGS = ROOT / "tools" / "training" / "configs"
SHA = "a" * 40


@pytest.fixture(scope="module")
def dataset(tmp_path_factory):
    folder = tmp_path_factory.mktemp("training")
    labels, frames, _record = small_dataset(folder)
    build_dataset.build(labels, frames, folder / "data", "det-2027.1", test_days=["2027-03-13"], manifests=folder / "manifests", drive_folder="det/masters")
    return folder


class StandInYolo:
    """What Ultralytics' YOLO is asked for here: `asked` keeps every call."""

    asked: list = []
    fail = None

    def __init__(self, path, task=None):
        self.path = Path(path)
        type(self).asked.append(("load", str(path)))

    def train(self, **settings):
        type(self).asked.append(("train", settings))
        if type(self).fail:
            raise type(self).fail
        weights = Path(settings["project"]) / settings["name"] / "weights"
        weights.mkdir(parents=True)
        (weights / "best.pt").write_bytes(b"best weights")
        return types.SimpleNamespace(results_dict={"metrics/mAP50(B)": np.float64(0.91), "fitness": 0.8})

    def export(self, **settings):
        type(self).asked.append(("export", settings))
        out = self.path.with_suffix(".onnx")
        out.write_bytes(b"onnx model")
        return str(out)


@pytest.fixture
def machine(monkeypatch):
    """A Colab-like machine: Ultralytics at the pinned version, torch with a GPU, a clean clone."""
    monkeypatch.setattr(StandInYolo, "asked", [])
    monkeypatch.setattr(StandInYolo, "fail", None)
    monkeypatch.setitem(sys.modules, "ultralytics", types.SimpleNamespace(YOLO=StandInYolo, __version__="8.4.12"))
    cuda = types.SimpleNamespace(is_available=lambda: True, get_device_name=lambda number: "Stand-in GPU")
    monkeypatch.setitem(sys.modules, "torch", types.SimpleNamespace(__version__="2.9.0", version=types.SimpleNamespace(cuda="12.6"), cuda=cuda))
    monkeypatch.setattr(train, "git_state", lambda: (SHA, []))
    monkeypatch.setattr(train, "is_committed", lambda path: ROOT in Path(path).resolve().parents)
    return monkeypatch


def run(dataset, tmp_path, *more, config=CONFIGS / "det_y26n_1280.yaml"):
    return train.main(["--config", str(config), "--data", str(dataset / "data"), "--runs", str(tmp_path / "runs"), "--manifests", str(dataset / "manifests"), *more])


def meta_of(tmp_path):
    (found,) = (tmp_path / "runs").glob("*/meta.json")
    return json.loads(found.read_text()), found.parent


# --- the configuration ---------------------------------------------------------------------------------------


def test_the_configuration_is_the_specs():
    config = train.load_config(CONFIGS / "det_y26n_1280.yaml")
    assert config["weights"] == "yolo26n.pt" and config["ultralytics"] == "8.4.12"
    asked = {"imgsz": 1280, "epochs": 250, "patience": 50, "batch": 16, "seed": 0, "deterministic": True, "degrees": 180.0, "fliplr": 0.5, "flipud": 0.5, "scale": 0.5}
    assert {key: config["train"][key] for key in asked} == asked
    assert config["export"]["imgsz"] == [736, 1280] and config["export"]["format"] == "onnx"
    kinds = {key for changes in config["ablations"].values() for key in changes}
    assert {"optimizer", "mosaic"} <= kinds
    small = train.load_config(CONFIGS / "det_y26s_1280.yaml")
    assert small["weights"] == "yolo26s.pt" and {**small, "name": 0, "weights": 0} == {**config, "name": 0, "weights": 0}


@pytest.mark.parametrize("change, words", [({"weigths": "x"}, "weigths"), ({"train": {"imgsz": 1280}}, "epochs"), ({"weights": "https://a.example/y.pt"}, "weights")])
def test_a_configuration_with_a_slip_in_it_is_refused(tmp_path, change, words):
    config = {**yaml.safe_load((CONFIGS / "det_y26n_1280.yaml").read_text()), **change}
    path = tmp_path / "c.yaml"
    path.write_text(yaml.safe_dump(config))
    with pytest.raises(train.TrainError, match=words):
        train.load_config(path)


# --- training ------------------------------------------------------------------------------------------------


def test_a_run_trains_what_the_configuration_says_and_leaves_its_record(dataset, tmp_path, machine, capsys):
    assert run(dataset, tmp_path) == 0
    meta, folder = meta_of(tmp_path)
    (_load, weights), (_train, settings) = StandInYolo.asked
    config = train.load_config(CONFIGS / "det_y26n_1280.yaml")
    assert {key: settings[key] for key in config["train"]} == config["train"]
    assert settings["data"] == str(dataset / "data" / "data.yaml") and Path(settings["project"]) / settings["name"] == folder
    assert Path(weights).name == "yolo26n.pt" and ROOT not in Path(weights).parents  # what Ultralytics fetches does not land in the repo
    assert meta["git_sha"] == SHA and meta["status"] == "finished" and meta["smoke"] is False and meta["ablation"] is None
    assert meta["config"]["sha256"] == det_manifest.sha256_of(CONFIGS / "det_y26n_1280.yaml")
    assert meta["manifest"] == {"id": "det-2027.1", "sha256": det_manifest.sha256_of(dataset / "manifests" / "det-2027.1.yaml")}
    assert meta["gpu"] == "Stand-in GPU" and {"python", "ultralytics", "torch", "cuda", "numpy", "opencv"} <= set(meta["versions"])
    assert meta["weights"] == {"file": "weights/best.pt", "sha256": det_manifest.sha256_of(folder / "weights" / "best.pt")} and meta["results"]["metrics/mAP50(B)"] == 0.91
    assert meta["classes"] == ["marker", "boundary_marker", "bullseye", "green_x", "bucket"] and meta["marker_classes"] == "separate"
    assert folder.name in capsys.readouterr().out


def test_a_dirty_tree_is_refused(dataset, tmp_path, machine, capsys):
    machine.setattr(train, "git_state", lambda: (SHA, [" M tools/training/train.py"]))
    assert run(dataset, tmp_path) == 2
    assert "not committed" in capsys.readouterr().err and StandInYolo.asked == [] and not (tmp_path / "runs").exists()


def test_a_configuration_that_no_commit_holds_is_refused(dataset, tmp_path, machine, capsys):
    """The record names a commit: a configuration from anywhere else could not be found again."""
    mine = tmp_path / "det_y26n_1280.yaml"
    mine.write_bytes((CONFIGS / "det_y26n_1280.yaml").read_bytes())
    assert run(dataset, tmp_path, config=mine) == 2
    assert "not a committed file" in capsys.readouterr().err and StandInYolo.asked == [] and not (tmp_path / "runs").exists()


def test_the_tree_is_really_asked(tmp_path, monkeypatch):
    def git(*words):
        subprocess.run(["git", "-c", "user.name=a", "-c", "user.email=a@example.com", *words], cwd=tmp_path, check=True, capture_output=True)

    git("init", "-q")
    (tmp_path / "a").write_text("1")
    git("add", "a")
    git("commit", "-q", "-m", "one")
    sha, changed = train.git_state(tmp_path)
    assert len(sha) == 40 and changed == []
    (tmp_path / "b").write_text("2")
    assert train.is_committed(tmp_path / "a", tmp_path) and not train.is_committed(tmp_path / "b", tmp_path) and not train.is_committed(tmp_path.parent / "c", tmp_path)
    assert len(train.git_state(tmp_path)[1]) == 1
    with pytest.raises(train.TrainError, match="git"):
        train.git_state(tmp_path / "nowhere")


def test_another_ultralytics_is_refused_and_so_is_none(dataset, tmp_path, machine, capsys):
    machine.setattr(sys.modules["ultralytics"], "__version__", "8.4.13")
    assert run(dataset, tmp_path) == 2 and "8.4.12" in capsys.readouterr().err
    machine.setitem(sys.modules, "ultralytics", None)
    assert run(dataset, tmp_path) == 2 and "not installed" in capsys.readouterr().err


def test_a_folder_that_is_not_the_manifests_is_refused(dataset, tmp_path, machine, capsys):
    label = next((dataset / "data" / "labels" / "train").glob("*.txt"))
    kept = label.read_text()
    label.write_text(kept + "0 0.5 0.5 0.1 0.1\n")
    try:
        assert run(dataset, tmp_path) == 2 and "labels" in capsys.readouterr().err
    finally:
        label.write_text(kept)
    other = tmp_path / "manifests"
    other.mkdir()
    (other / "det-2027.1.yaml").write_text((dataset / "manifests" / "det-2027.1.yaml").read_text() + "\n# touched\n")
    assert train.main(["--config", str(CONFIGS / "det_y26n_1280.yaml"), "--data", str(dataset / "data"), "--runs", str(tmp_path / "runs"), "--manifests", str(other)]) == 2
    assert "another manifest" in capsys.readouterr().err and StandInYolo.asked == []


def test_a_data_file_that_points_at_the_test_frames_is_refused(dataset, tmp_path, machine, capsys):
    """Ultralytics reads its folders from data.yaml: an edited one could train on the held-out days, under a clean manifest's name."""
    listing = dataset / "data" / "data.yaml"
    kept = listing.read_text()
    listing.write_text(kept.replace("images/train", "images/test"))
    try:
        assert run(dataset, tmp_path) == 2 and "data.yaml" in capsys.readouterr().err and StandInYolo.asked == []
        listing.unlink()
        assert run(dataset, tmp_path) == 2 and "data.yaml" in capsys.readouterr().err
    finally:
        listing.write_text(kept)


def test_the_record_is_there_from_the_start_and_names_the_weights_it_started_from(dataset, tmp_path, machine):
    seen = {}

    class Watching(StandInYolo):
        def __init__(self, path, task=None):
            super().__init__(path, task)
            self.path.write_bytes(b"fetched")  # as Ultralytics does with a name it does not find

        def train(self, **settings):
            seen.update(json.loads((Path(settings["project"]) / settings["name"] / "meta.json").read_text()))
            return super().train(**settings)

    machine.setattr(sys.modules["ultralytics"], "YOLO", Watching)
    assert run(dataset, tmp_path) == 0 and seen["status"] == "started" and seen["git_sha"] == SHA and "weights" not in seen
    meta, folder = meta_of(tmp_path)
    assert meta["start_weights"] == {"file": "yolo26n.pt", "sha256": det_manifest.sha256_of(folder.parent / "weights" / "yolo26n.pt")}


def test_runs_do_not_go_into_the_repo(dataset, tmp_path, machine, capsys):
    assert train.main(["--config", str(CONFIGS / "det_y26n_1280.yaml"), "--data", str(dataset / "data"), "--runs", str(ROOT / "runs"), "--manifests", str(dataset / "manifests")]) == 2
    assert "outside the repo" in capsys.readouterr().err


def test_a_smoke_run_is_short_and_says_what_it_is(dataset, tmp_path, machine):
    sys.modules["torch"].cuda.is_available = lambda: False
    assert run(dataset, tmp_path, "--smoke") == 0
    meta, folder = meta_of(tmp_path)
    settings = StandInYolo.asked[1][1]
    assert settings["epochs"] == 1 and settings["batch"] <= 2 and settings["workers"] == 0 and settings["seed"] == 0
    assert meta["smoke"] is True and "smoke" in folder.name and meta["gpu"] is None


def test_a_whole_run_needs_a_gpu(dataset, tmp_path, machine, capsys):
    sys.modules["torch"].cuda.is_available = lambda: False
    assert run(dataset, tmp_path) == 2 and "GPU" in capsys.readouterr().err


def test_an_ablation_changes_its_own_settings_only(dataset, tmp_path, machine, capsys):
    assert run(dataset, tmp_path, "--ablation", "mosaic_off") == 0
    meta, _folder = meta_of(tmp_path)
    settings, base = StandInYolo.asked[1][1], train.load_config(CONFIGS / "det_y26n_1280.yaml")["train"]
    assert settings["mosaic"] == 0.0 and {key for key in base if settings[key] != base[key]} == {"mosaic"} and meta["ablation"] == "mosaic_off"
    assert run(dataset, tmp_path, "--ablation", "nothing") == 2 and "mosaic_off" in capsys.readouterr().err


def test_a_run_that_falls_over_is_recorded_as_failed(dataset, tmp_path, machine, capsys):
    machine.setattr(StandInYolo, "fail", RuntimeError("CUDA out of memory"))
    assert run(dataset, tmp_path) == 2 and "out of memory" in capsys.readouterr().err
    meta, _folder = meta_of(tmp_path)
    assert meta["status"] == "failed" and "out of memory" in meta["error"] and "weights" not in meta


# --- the export ----------------------------------------------------------------------------------------------


def stand_in_onnx(monkeypatch, shape=(1, 3, 736, 1280), names=None, **metadata):
    names = names or {0: "marker", 1: "boundary_marker", 2: "bullseye", 3: "green_x", 4: "bucket"}
    values = {"stride": 32, "task": "detect", "batch": 1, "imgsz": [736, 1280], "names": names, "description": "a: b", **metadata}
    dims = [types.SimpleNamespace(dim_value=value) for value in shape]
    picture = types.SimpleNamespace(type=types.SimpleNamespace(tensor_type=types.SimpleNamespace(shape=types.SimpleNamespace(dim=dims))))
    model = types.SimpleNamespace(graph=types.SimpleNamespace(input=[picture]), metadata_props=[types.SimpleNamespace(key=key, value=str(value)) for key, value in values.items()])
    monkeypatch.setitem(sys.modules, "onnx", types.SimpleNamespace(load=lambda path, load_external_data=True: model))


@pytest.fixture
def trained(dataset, tmp_path, machine):
    assert run(dataset, tmp_path) == 0
    return meta_of(tmp_path)[1]


def test_the_export_is_onnx_at_736_by_1280_and_joins_the_runs_record(trained, machine, capsys):
    stand_in_onnx(machine)
    assert export.main(["--run", str(trained)]) == 0
    settings = StandInYolo.asked[-1][1]
    assert settings["format"] == "onnx" and settings["imgsz"] == (736, 1280) and settings["dynamic"] is False and settings["half"] is False and settings["batch"] == 1
    meta = json.loads((trained / "meta.json").read_text())
    assert meta["onnx"] == {"file": "weights/best.onnx", "sha256": det_manifest.sha256_of(trained / "weights" / "best.onnx"), "input_shape": [736, 1280]} and meta["status"] == "finished"


@pytest.mark.parametrize("change, words", [({"shape": (1, 3, 1280, 736)}, "736 x 1280"), ({"names": {0: "kite"}}, "kite")])
def test_an_export_of_another_shape_or_other_classes_is_refused(trained, machine, capsys, change, words):
    stand_in_onnx(machine, **change)
    assert export.main(["--run", str(trained)]) == 2 and words in capsys.readouterr().err
    assert "onnx" not in json.loads((trained / "meta.json").read_text())


def test_weights_that_are_not_the_runs_are_not_exported(trained, machine, capsys):
    (trained / "weights" / "best.pt").write_bytes(b"other weights")
    assert export.main(["--run", str(trained)]) == 2 and "sha256" in capsys.readouterr().err


# --- the engine ----------------------------------------------------------------------------------------------


@pytest.fixture
def exported(trained, machine):
    stand_in_onnx(machine)
    assert export.main(["--run", str(trained)]) == 0
    return trained


@pytest.fixture
def jetson(machine, tmp_path):
    """An Orin Nano with TensorRT, as files and answers."""
    root = tmp_path / "jetson"
    (root / "etc").mkdir(parents=True)
    (root / "etc" / "nv_tegra_release").write_text("# R36 (release), REVISION: 4.3\n")
    (root / "proc" / "device-tree").mkdir(parents=True)
    (root / "proc" / "device-tree" / "model").write_bytes(b"NVIDIA Jetson Orin Nano Developer Kit\0")
    machine.setattr(build_engine, "ROOT", root)
    answers = {"dpkg-query": "6.2+b77", "nvpmodel": "NV Power Mode: MAXN_SUPER\n2\n"}
    machine.setattr(build_engine, "ask", lambda *command: answers[command[0]])
    machine.setitem(sys.modules, "tensorrt", types.SimpleNamespace(__version__="10.3.0"))
    asked = []

    def onnx2engine(onnx_file, engine_file=None, **settings):
        asked.append((onnx_file, settings))
        header = json.dumps(settings["metadata"]).encode()
        Path(engine_file).write_bytes(len(header).to_bytes(4, "little") + header + b"engine")

    machine.setitem(sys.modules, "ultralytics.utils", types.SimpleNamespace())
    machine.setitem(sys.modules, "ultralytics.utils.export", types.SimpleNamespace())
    machine.setitem(sys.modules, "ultralytics.utils.export.engine", types.SimpleNamespace(onnx2engine=onnx2engine))
    return types.SimpleNamespace(asked=asked, answers=answers, root=root)


def test_the_engine_is_fp16_from_the_runs_onnx_with_what_built_it_beside_it(exported, jetson, tmp_path):
    out = tmp_path / "engines"
    assert build_engine.main(["--run", str(exported), "--out", str(out)]) == 0
    ((onnx_file, settings),) = jetson.asked
    assert onnx_file == str(exported / "weights" / "best.onnx") and settings["half"] is True and settings["int8"] is False and settings["dynamic"] is False and settings["shape"] == (1, 3, 736, 1280)
    assert settings["metadata"]["imgsz"] == [736, 1280] and settings["metadata"]["names"][0] == "marker" and settings["metadata"]["stride"] == 32 and settings["metadata"]["description"] == "a: b"
    (engine,) = out.glob("*.engine")
    record = json.loads(engine.with_name(engine.name + ".json").read_text())
    meta = json.loads((exported / "meta.json").read_text())
    assert engine.stem == meta["run_id"]
    assert record == {"file": engine.name, "sha256": det_manifest.sha256_of(engine), "onnx_sha256": meta["onnx"]["sha256"], "run": meta["run_id"], "input_shape": [736, 1280], "precision": "fp16",
                      "device": "NVIDIA Jetson Orin Nano Developer Kit", "jetpack": "6.2+b77", "tensorrt": "10.3.0", "power_mode": "MAXN_SUPER"}  # fmt: skip


def test_an_engine_is_not_built_from_another_onnx_or_off_the_jetson(exported, jetson, tmp_path, capsys):
    (jetson.root / "etc" / "nv_tegra_release").unlink()
    assert build_engine.main(["--run", str(exported), "--out", str(tmp_path / "e")]) == 2 and "Jetson" in capsys.readouterr().err
    (jetson.root / "etc" / "nv_tegra_release").write_text("R36")
    (exported / "weights" / "best.onnx").write_bytes(b"other")
    assert build_engine.main(["--run", str(exported), "--out", str(tmp_path / "e")]) == 2 and "sha256" in capsys.readouterr().err
    assert jetson.asked == []


def test_an_engine_is_not_built_into_the_repo(exported, jetson, capsys):
    assert build_engine.main(["--run", str(exported), "--out", str(ROOT / "e")]) == 2 and "repo" in capsys.readouterr().err
    assert jetson.asked == [] and not (ROOT / "e").exists()


def test_an_engine_whose_power_mode_is_not_known_says_unknown(exported, jetson, tmp_path):
    jetson.answers["nvpmodel"] = ""
    assert build_engine.main(["--run", str(exported), "--out", str(tmp_path / "e")]) == 0
    (record,) = (tmp_path / "e").glob("*.json")
    assert json.loads(record.read_text())["power_mode"] == "unknown"


def test_the_shell_script_refuses_a_machine_that_is_no_jetson():
    script = ROOT / "tools" / "training" / "build_engine.sh"
    assert subprocess.run(["bash", "-n", str(script)]).returncode == 0
    if Path("/etc/nv_tegra_release").exists():
        pytest.skip("this is a Jetson")
    result = subprocess.run(["bash", str(script), "--run", "x", "--out", "y"], capture_output=True, text=True)
    assert result.returncode == 2 and "Jetson" in result.stderr


# --- the parity check ----------------------------------------------------------------------------------------


def found(cx, cy, score, class_id="marker", size=20.0):
    return contract.Detection(class_id, score, cx, cy, size, size)


def test_average_precision_on_cases_worked_by_hand():
    truths = [[found(100, 100, 1.0)], [found(200, 200, 1.0)]]
    assert det_metrics.average_precision([[found(101, 100, 0.9)], [found(200, 201, 0.8)]], truths, "marker") == pytest.approx(1.0)
    assert det_metrics.average_precision([[found(100, 100, 0.9)], []], truths, "marker") == pytest.approx(0.5)
    # A false alarm above the second find: precision 1 up to recall 0.5, then 2 of 3.
    assert det_metrics.average_precision([[found(100, 100, 0.9), found(500, 500, 0.85)], [found(200, 200, 0.8)]], truths, "marker") == pytest.approx(0.5 + 0.5 * 2 / 3)
    # The second box on one marker is a false alarm.
    assert det_metrics.average_precision([[found(100, 100, 0.9), found(101, 101, 0.85)], [found(200, 200, 0.8)]], truths, "marker") == pytest.approx(0.5 + 0.5 * 2 / 3)
    assert det_metrics.average_precision([[], []], truths, "bullseye") is None  # none to find: no score, not zero
    assert det_metrics.average_precision([[found(100, 100, 0.9, "bullseye")], []], truths, "marker") == 0.0
    assert det_metrics.iou(found(0, 0, 1), found(10, 0, 1)) == pytest.approx(1 / 3)
    # The line is IoU 0.5: boxes of 20 pixels, 6.6 apart, share 0.504; 6.8 apart, 0.493.
    assert det_metrics.average_precision([[found(106.6, 100, 0.9)]], truths[:1], "marker") == 1.0 and det_metrics.average_precision([[found(106.8, 100, 0.9)]], truths[:1], "marker") == 0.0
    assert det_metrics.mean_ap([[found(100, 100, 0.9)], []], truths, ("marker", "bullseye")) == pytest.approx(0.5)


class LabelReader:
    """A stand-in model that answers with the picture's own labels, but for the pictures whose number `misses` holds."""

    def __init__(self, folder, misses=()):
        self.labels = {path.stem: path.read_text().split("\n") for path in (folder / "labels" / "val").glob("*.txt")}
        self.order, self.misses, self.calls = [], set(misses), []

    def __call__(self, image, conf, verbose, imgsz=None):
        number = len(self.calls)
        self.calls.append((image.shape, conf, imgsz))
        boxes = []
        for line in self.labels[f"p{int(image[0, 0, 0]) + 256 * int(image[0, 0, 1])}"]:
            if line and number not in self.misses:
                kind, cx, cy, w, h = (float(value) for value in line.split())
                xyxy = ((cx - w / 2) * 1280, (cy - h / 2) * 720, (cx + w / 2) * 1280, (cy + h / 2) * 720)
                boxes.append(types.SimpleNamespace(xyxy=[xyxy], conf=[0.9], cls=[kind]))
        return [types.SimpleNamespace(boxes=boxes)]


@pytest.fixture(scope="module")
def pictures(tmp_path_factory):
    """A training folder of 310 small-file validation pictures, each with one marker, and its manifest's stand-in."""
    import cv2

    folder = tmp_path_factory.mktemp("pictures") / "data"
    for kind in ("images", "labels"):
        (folder / kind / "val").mkdir(parents=True)
    picture = np.zeros((720, 1280, 3), np.uint8)
    for number in range(310):
        picture[0, 0] = (number % 256, number // 256, 0)
        cv2.imwrite(str(folder / "images" / "val" / f"p{number}.png"), picture, [cv2.IMWRITE_PNG_COMPRESSION, 1])
        (folder / "labels" / "val" / f"p{number}.txt").write_text(f"0 {0.1 + 0.002 * number:.6f} 0.5 0.02 0.03\n")
    return folder


@pytest.fixture
def validation(pictures, tmp_path):
    return Path(shutil.copytree(pictures, tmp_path / "data"))


def test_the_engine_may_lose_a_hundredth_of_map50_and_no_more(validation):
    whole = LabelReader(validation)
    report = parity.compare(whole, LabelReader(validation, misses=range(3)), validation, ["marker"])
    assert report["images"] == 300 and len(whole.calls) == 300 and report["map50_weights"] == pytest.approx(1.0) and report["loss"] == pytest.approx(0.01) and report["passed"] is True
    assert whole.calls[0] == ((720, 1280, 3), parity.CONFIDENCE, (736, 1280))
    worse = parity.compare(LabelReader(validation), LabelReader(validation, misses=range(4)), validation, ["marker"])
    assert worse["loss"] > 0.01 and worse["passed"] is False
    better = parity.compare(LabelReader(validation, misses=range(9)), LabelReader(validation), validation, ["marker"])
    assert better["passed"] is True and better["loss"] < 0


def test_fewer_than_300_pictures_is_no_parity_check(validation):
    for number in range(20):
        (validation / "images" / "val" / f"p{number}.png").unlink()
    with pytest.raises(parity.ParityError, match="290"):
        parity.compare(LabelReader(validation), LabelReader(validation), validation, ["marker"])


def test_two_models_that_find_nothing_are_no_parity(validation):
    nothing = range(300)
    with pytest.raises(parity.ParityError, match="weights find nothing"):
        parity.compare(LabelReader(validation, misses=nothing), LabelReader(validation, misses=nothing), validation, ["marker"])


def test_a_picture_that_cannot_be_read_is_no_parity(validation):
    for path in (validation / "images" / "val").glob("*.png"):
        path.write_bytes(b"cut short")
    with pytest.raises(parity.ParityError, match="could not be read"):
        parity.compare(LabelReader(validation), LabelReader(validation), validation, ["marker"])


def test_the_parity_command_asks_the_weights_and_the_engine_and_only_the_runs_own(exported, jetson, dataset, tmp_path, machine, monkeypatch, capsys):
    assert build_engine.main(["--run", str(exported), "--out", str(tmp_path / "e")]) == 0
    (engine,) = (tmp_path / "e").glob("*.engine")
    beside, asked = engine.with_name(engine.name + ".json"), []
    record, meta = json.loads(beside.read_text()), json.loads((exported / "meta.json").read_text())
    monkeypatch.setattr(parity, "compare", lambda weights, built, data, names: asked.append((weights.path, built.path, data, names)) or {"images": 300, "loss": 0.0, "passed": True})
    base = {"--run": exported, "--engine": engine, "--data": dataset / "data", "--out": tmp_path / "parity.json"}

    def check(**changes):
        code = parity.main([str(item) for pair in {**base, **{f"--{key}": value for key, value in changes.items()}}.items() for item in pair])
        return code, capsys.readouterr().err

    assert check()[0] == 0 and asked == [(exported / "weights" / "best.pt", engine, dataset / "data", meta["classes"])]
    machine.setitem(sys.modules, "tensorrt", types.SimpleNamespace(__version__="10.7.0"))
    code, said = check()
    assert code == 2 and "10.7.0" in said  # the machine's own TensorRT, not the record's word
    machine.setitem(sys.modules, "tensorrt", types.SimpleNamespace(__version__="10.3.0"))
    for change, words in (({"onnx_sha256": "0" * 64}, "exported again"), ({"run": "another"}, "not this run's")):
        beside.write_text(json.dumps({**record, **change}))
        code, said = check()
        assert code == 2 and words in said
    beside.unlink()
    assert check()[0] == 2
    beside.write_text(json.dumps(record))
    (exported / "meta.json").write_text(json.dumps({**meta, "smoke": True}))
    code, said = check()
    assert code == 2 and "smoke" in said
    (exported / "meta.json").write_text(json.dumps({**meta, "manifest": {"id": "det-2027.8", "sha256": "0" * 64}}))
    code, said = check()
    assert code == 2 and "not the dataset" in said and len(asked) == 1


def test_the_parity_command_names_the_weights_and_the_engine_it_compared(exported, jetson, dataset, tmp_path, machine, monkeypatch, capsys):
    assert build_engine.main(["--run", str(exported), "--out", str(tmp_path / "e")]) == 0
    (engine,) = (tmp_path / "e").glob("*.engine")
    arguments = ["--run", str(exported), "--engine", str(engine), "--data", str(dataset / "data"), "--out", str(tmp_path / "parity.json")]
    assert parity.main(arguments) == 2 and "300" in capsys.readouterr().err  # the small dataset has one validation picture
    monkeypatch.setattr(parity, "compare", lambda weights, built, data, names: {"images": 300, "loss": 0.02, "passed": False})
    assert parity.main(arguments) == 1
    report = json.loads((tmp_path / "parity.json").read_text())
    assert report["engine_sha256"] == det_manifest.sha256_of(engine) and report["weights_sha256"] == det_manifest.sha256_of(exported / "weights" / "best.pt") and report["passed"] is False
    assert report["manifest"]["id"] == "det-2027.1" and report["run"] == json.loads((exported / "meta.json").read_text())["run_id"]
    monkeypatch.setattr(parity, "compare", lambda weights, built, data, names: {"images": 300, "loss": 0.0, "passed": True})
    assert parity.main(arguments) == 0
    engine.write_bytes(b"another")
    assert parity.main(arguments) == 2 and "record" in capsys.readouterr().err
