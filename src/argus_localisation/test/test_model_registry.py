"""The model registry as the aircraft reads it (DAT-04): which engine a model id is, and every reason not to fly it."""

import copy
import hashlib
import sys
import types
from pathlib import Path

import pytest
import yaml

SRC = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(SRC / "argus_localisation"), str(SRC / "drone_mission_core")]

from argus_localisation import model_registry as registry  # noqa: E402

ENGINE = b"a stand-in engine"


def digest(data):
    return hashlib.sha256(data).hexdigest()


def built(**changes):
    return {"file": "det-a.engine", "sha256": digest(ENGINE), "onnx_sha256": "c" * 64, "run": "run-a", "input_shape": [736, 1280], "precision": "fp16", "device": "Jetson Orin Nano", "jetpack": "6.2",
            "tensorrt": "10.3.0", "power_mode": "MAXN_SUPER", **changes}  # fmt: skip


def model(**changes):
    return {"task": "detect", "status": "candidate", "classes": ["marker", "bullseye"], "marker_classes": "separate", "manifest": {"id": "det-2027.1", "sha256": "a" * 64},
            "run": {"id": "run-a", "git_sha": "b" * 40, "config_sha256": "d" * 64}, "versions": {"ultralytics": "8.4.12"}, "weights": {"location": "runs/run-a/weights/best.pt", "sha256": "e" * 64},
            "onnx": {"location": "runs/run-a/weights/best.onnx", "sha256": "c" * 64}, "input_shape": [736, 1280], "engines": [built()], "evaluation": None, **changes}  # fmt: skip


def evaluated(**changes):
    return {"report": "docs/results/x.md", "sha256": "f" * 64, "engine_sha256": digest(ENGINE), **changes}


def written(tmp_path, **models):
    path = tmp_path / "registry.yaml"
    path.write_text(yaml.safe_dump({"schema": 1, "models": models}))
    return path


@pytest.fixture
def aircraft(tmp_path):
    """A folder of engines with one in it, as on the Jetson."""
    folder = tmp_path / "engines"
    folder.mkdir()
    (folder / "det-a.engine").write_bytes(ENGINE)
    return folder


def resolve(tmp_path, aircraft, entry=None, tensorrt="10.3.0", name="det-a"):
    return registry.flight_engine(written(tmp_path, **{"det-a": entry or model()}), name, aircraft, tensorrt)


def test_a_model_id_gives_its_engine_and_its_classes(tmp_path, aircraft):
    found = resolve(tmp_path, aircraft)
    assert found.path == aircraft / "det-a.engine" and found.classes == ("marker", "bullseye") and found.status == "candidate" and found.sha256 == digest(ENGINE)


def test_the_engine_is_the_one_built_for_the_installed_tensorrt(tmp_path, aircraft):
    (aircraft / "old.engine").write_bytes(b"old")
    both = model(engines=[built(file="old.engine", sha256=digest(b"old"), tensorrt="8.6.2"), built()])
    assert resolve(tmp_path, aircraft, both).path.name == "det-a.engine" and resolve(tmp_path, aircraft, both, "8.6.2").path.name == "old.engine"


def test_a_promotion_is_of_the_engine_that_was_evaluated_and_no_other(tmp_path, aircraft):
    """The model's engine for another TensorRT has other bytes and its own speed: nobody has tested it."""
    (aircraft / "new.engine").write_bytes(b"rebuilt")
    both = model(status="promoted", evaluation=evaluated(), engines=[built(), built(file="new.engine", sha256=digest(b"rebuilt"), tensorrt="10.7.0")])
    assert resolve(tmp_path, aircraft, both).promoted is True and resolve(tmp_path, aircraft, both, "10.7.0").promoted is False
    assert resolve(tmp_path, aircraft).promoted is False


def test_two_jetsons_engines_of_one_name_are_told_apart_by_their_sha256(tmp_path, aircraft):
    """build_engine names an engine after its run: the same name on every Jetson, and other bytes."""
    assert resolve(tmp_path, aircraft, model(engines=[built(sha256="1" * 64), built()])).sha256 == digest(ENGINE)
    with pytest.raises(registry.RegistryError, match="another sha256"):
        resolve(tmp_path, aircraft, model(engines=[built(sha256="1" * 64), built(sha256="2" * 64)]))


@pytest.mark.parametrize(
    "changes, words",
    [
        ({"engines": []}, "no engine"),
        ({"engines": [built(tensorrt="8.6.2")]}, "TensorRT 8.6.2.*10.3.0"),
        ({"engines": [built(sha256="0" * 64)]}, "sha256"),
        ({"engines": [built(file="gone.engine")]}, "gone.engine is not in"),
        ({"status": "retired"}, "retired"),
        ({"task": "digit"}, "digit"),
        ({"marker_classes": "merged"}, "merged"),  # nothing in flight tells the two apart again yet
        ({"input_shape": [1280, 1280], "engines": [built(input_shape=[1280, 1280])]}, "736 x 1280"),
        ({"engines": [built(precision="int8")]}, "fp16"),
    ],
)
def test_what_must_not_fly_is_refused_with_the_reason(tmp_path, aircraft, changes, words):
    with pytest.raises(registry.RegistryError, match=words):
        resolve(tmp_path, aircraft, model(**changes))


def test_an_engine_changed_on_the_disk_is_refused(tmp_path, aircraft):
    (aircraft / "det-a.engine").write_bytes(ENGINE + b"!")
    with pytest.raises(registry.RegistryError, match="sha256"):
        resolve(tmp_path, aircraft)


def test_a_setting_left_empty_or_a_model_nobody_registered_is_named(tmp_path, aircraft):
    path = written(tmp_path, **{"det-a": model()})
    for arguments, words in (((path, "", aircraft), "model_id"), (("", "det-a", aircraft), "model_registry_path"), ((path, "det-a", ""), "engine_dir"), ((path, "det-b", aircraft), "det-b.*det-a"), ((tmp_path / "none.yaml", "det-a", aircraft), "could not be read")):
        with pytest.raises(registry.RegistryError, match=words):
            registry.flight_engine(*arguments, "10.3.0")


@pytest.mark.parametrize(
    "change, words",
    [
        (lambda entry: entry.pop("manifest"), "manifest"),
        (lambda entry: entry.update(status="flying"), "status"),
        (lambda entry: entry.update(classes=["kite"]), "kite"),
        (lambda entry: entry.update(status="promoted"), "evaluation"),
        (lambda entry: entry.update(status="promoted", evaluation=evaluated(engine_sha256=None)), "evaluation"),
        (lambda entry: entry.update(status="promoted", evaluation=evaluated(engine_sha256="9" * 64)), "evaluation"),  # an engine the model does not have
        (lambda entry: entry["engines"][0].pop("tensorrt"), "tensorrt"),
        (lambda entry: entry["engines"][0].update(onnx_sha256="0" * 64), "another ONNX"),
        (lambda entry: entry["engines"][0].update(file="../det-a.engine"), "file"),
        (lambda entry: entry["weights"].update(location="https://drive.example/x?key=1"), "location"),
        (lambda entry: entry["weights"].update(sha256="short"), "sha256"),
    ],
)
def test_a_registry_that_is_not_whole_is_refused(tmp_path, change, words):
    entry = copy.deepcopy(model())
    change(entry)
    with pytest.raises(registry.RegistryError, match=words):
        registry.load(written(tmp_path, **{"det-a": entry}))


def test_one_model_a_task_is_promoted(tmp_path):
    promoted = model(status="promoted", evaluation=evaluated())
    with pytest.raises(registry.RegistryError, match="det-a, det-b"):
        registry.load(written(tmp_path, **{"det-a": promoted, "det-b": promoted}))
    registry.load(written(tmp_path, **{"det-a": promoted, "digits-a": {**promoted, "task": "digit"}, "det-b": model()}))


def test_tensorrts_version_is_asked_of_tensorrt(monkeypatch):
    monkeypatch.setitem(sys.modules, "tensorrt", types.SimpleNamespace(__version__="10.3.0"))
    assert registry.installed_tensorrt() == "10.3.0"
    monkeypatch.setitem(sys.modules, "tensorrt", None)
    with pytest.raises(registry.RegistryError, match="TensorRT"):
        registry.installed_tensorrt()


def test_the_repos_own_registry_can_be_read():
    committed = registry.load(SRC.parent / "tools" / "training" / "registry.yaml")
    assert all(entry["status"] in registry.STATUSES for entry in committed["models"].values())
