"""The model registry's tool (DAT-04): a run and its engines entered from their own records."""

import json
import sys
import types

import pytest
import yaml
from training_fixtures import ROOT

import registry as tool  # noqa: E402  (tools/training, from training_fixtures)
from argus_localisation import model_registry


@pytest.fixture
def run(tmp_path):
    """A finished, exported run's folder, as train.py and export.py leave it."""
    folder = tmp_path / "det_y26n_1280-x"
    (folder / "weights").mkdir(parents=True)
    (folder / "weights" / "best.pt").write_bytes(b"weights")
    (folder / "weights" / "best.onnx").write_bytes(b"onnx")
    meta = {"run_id": folder.name, "status": "finished", "smoke": False, "ablation": None, "git_sha": "b" * 40, "config": {"file": "c.yaml", "sha256": "d" * 64}, "manifest": {"id": "det-2027.1", "sha256": "a" * 64},
            "classes": ["marker"], "marker_classes": "separate", "versions": {"ultralytics": "8.4.12", "torch": "2.9"}, "weights": {"file": "weights/best.pt", "sha256": tool.sha256_of(folder / "weights" / "best.pt")},
            "onnx": {"file": "weights/best.onnx", "sha256": tool.sha256_of(folder / "weights" / "best.onnx"), "input_shape": [736, 1280]}}  # fmt: skip
    (folder / "meta.json").write_text(json.dumps(meta))
    return folder


def change_meta(run, **changes):
    meta = {**json.loads((run / "meta.json").read_text()), **changes}
    (run / "meta.json").write_text(json.dumps(meta))
    return meta


def engine_record(tmp_path, run, **changes):
    meta = json.loads((run / "meta.json").read_text())
    record = {"file": f"{run.name}.engine", "sha256": "1" * 64, "onnx_sha256": meta["onnx"]["sha256"], "run": run.name, "input_shape": [736, 1280], "precision": "fp16", "device": "Jetson", "jetpack": "6.2", "tensorrt": "10.3.0", "power_mode": "MAXN_SUPER", **changes}
    path = tmp_path / "engine.json"
    path.write_text(json.dumps(record))
    return path


@pytest.fixture
def call(tmp_path):
    path = tmp_path / "registry.yaml"
    path.write_text("schema: 1\nmodels: {}\n")
    return lambda *words: tool.main(["--registry", str(path), *map(str, words)]), path


def test_a_run_and_its_engine_are_entered_and_shown(call, run, tmp_path, capsys):
    tell, path = call
    assert tell("add", "--id", "det-a", "--run", run, "--drive-folder", "training/runs") == 0
    assert tell("add-engine", "--id", "det-a", "--record", engine_record(tmp_path, run)) == 0
    entry = model_registry.load(path)["models"]["det-a"]
    assert entry["status"] == "candidate" and entry["classes"] == ["marker"] and entry["weights"]["location"] == f"training/runs/{run.name}/weights/best.pt" and entry["evaluation"] is None
    assert entry["run"] == {"id": run.name, "git_sha": "b" * 40, "config_sha256": "d" * 64} and entry["engines"][0]["tensorrt"] == "10.3.0"
    assert path.read_text().startswith("#")  # what the file is, for whoever opens it
    capsys.readouterr()
    assert tell("show", "--id", "det-a") == 0
    said = capsys.readouterr().out
    assert "1" * 64 in said and "candidate" in said  # the engine's sha256, for go.py's --engine-sha256
    assert tell("check") == 0


@pytest.mark.parametrize("changes, words", [({"smoke": True}, "smoke"), ({"status": "started"}, "not finished"), ({"onnx": None}, "export")])
def test_a_run_that_is_no_model_is_not_entered(call, run, capsys, changes, words):
    tell, path = call
    change_meta(run, **changes)
    assert tell("add", "--id", "det-a", "--run", run, "--drive-folder", "training/runs") == 2 and words in capsys.readouterr().err
    assert yaml.safe_load(path.read_text())["models"] == {}


@pytest.mark.parametrize("part", ["weights", "onnx"])
def test_files_that_are_not_the_runs_own_are_not_entered(call, run, capsys, part):
    tell, path = call
    meta = json.loads((run / "meta.json").read_text())
    (run / meta[part]["file"]).write_bytes(b"trained again since")
    assert tell("add", "--id", "det-a", "--run", run, "--drive-folder", "training/runs") == 2 and "another sha256" in capsys.readouterr().err
    assert yaml.safe_load(path.read_text())["models"] == {}


def test_an_entry_is_not_written_over_and_an_engine_of_another_onnx_is_refused(call, run, tmp_path, capsys):
    tell, path = call
    assert tell("add", "--id", "det-a", "--run", run, "--drive-folder", "training/runs") == 0
    kept = path.read_text()
    assert tell("add", "--id", "det-a", "--run", run, "--drive-folder", "training/runs") == 2 and "det-a" in capsys.readouterr().err
    assert tell("add-engine", "--id", "det-a", "--record", engine_record(tmp_path, run, onnx_sha256="0" * 64)) == 2 and "another ONNX" in capsys.readouterr().err
    assert path.read_text() == kept
    assert tell("add-engine", "--id", "det-a", "--record", engine_record(tmp_path, run)) == 0
    assert tell("add-engine", "--id", "det-a", "--record", engine_record(tmp_path, run)) == 2 and "already" in capsys.readouterr().err


def test_a_model_is_retired_here_and_promoted_only_by_its_evaluation(call, run, capsys):
    tell, path = call
    assert tell("add", "--id", "det-a", "--run", run, "--drive-folder", "training/runs") == 0
    with pytest.raises(SystemExit):
        tell("promote", "--id", "det-a")
    assert "invalid choice" in capsys.readouterr().err
    assert tell("retire", "--id", "det-a") == 0 and model_registry.load(path)["models"]["det-a"]["status"] == "retired"


def test_the_nodes_own_check_can_be_made_before_go_and_names_the_engine_for_it(call, run, tmp_path, monkeypatch, capsys):
    """The node refuses with a line in its log and the mission does not wait for it: this is the look before that."""
    tell, path = call
    engines = tmp_path / "engines"
    engines.mkdir()
    engine = engines / f"{run.name}.engine"
    engine.write_bytes(b"built")
    assert tell("add", "--id", "det-a", "--run", run, "--drive-folder", "training/runs") == 0
    assert tell("add-engine", "--id", "det-a", "--record", engine_record(tmp_path, run, sha256=tool.sha256_of(engine))) == 0
    monkeypatch.setitem(sys.modules, "tensorrt", types.SimpleNamespace(__version__="10.3.0"))
    kept = path.read_text()
    capsys.readouterr()
    assert tell("flight-check", "--id", "det-a", "--engine-dir", engines) == 0
    said = capsys.readouterr().out
    assert f"--engine {engine} --engine-sha256 {tool.sha256_of(engine)}" in said and "candidate" in said
    monkeypatch.setitem(sys.modules, "tensorrt", types.SimpleNamespace(__version__="10.7.0"))
    assert tell("flight-check", "--id", "det-a", "--engine-dir", engines) == 2 and "10.7.0" in capsys.readouterr().err
    monkeypatch.setitem(sys.modules, "tensorrt", types.SimpleNamespace(__version__="10.3.0"))
    engine.write_bytes(b"swapped")
    assert tell("flight-check", "--id", "det-a", "--engine-dir", engines) == 2 and "sha256" in capsys.readouterr().err
    assert path.read_text() == kept


def test_an_address_is_not_a_place_on_the_drive(call, run, capsys):
    tell, _path = call
    assert tell("add", "--id", "det-a", "--run", run, "--drive-folder", "https://drive.example/a?key=b") == 2 and "drive-folder" in capsys.readouterr().err
    assert (ROOT / "tools" / "training" / "registry.yaml").is_file() and "model_registry" in sys.modules["argus_localisation.model_registry"].__name__
