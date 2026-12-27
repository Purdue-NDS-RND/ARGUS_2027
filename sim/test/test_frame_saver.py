"""The frame saver and the two scenario keys of the marker-homing diagnosis: `save_frames` and `axis_bars`. No ROS, no Gazebo."""

import json
import sys
from pathlib import Path

import pytest

SIM = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM))

import frame_saver  # noqa: E402
from runner import events  # noqa: E402
from scenario.build import BASE_WORLD, BuildError, build_run, without_axis_bars  # noqa: E402

MARKER = SIM / "scenarios" / "recovery" / "marker_homing.yaml"
PICKUP = SIM / "scenarios" / "recovery" / "pickup_detector.yaml"
BARS = ('<visual name="r">', '<visual name="g">', '<visual name="b">')


def scenario_with(tmp_path, source: Path, extra: str) -> Path:
    path = tmp_path / source.name
    path.write_text(source.read_text() + extra)
    return path


# --- which frames are kept ---


def test_the_stretch_is_counted_in_the_frames_own_stamps_from_the_log_line():
    plan = frame_saver.Plan("CLIMB -> RETURN", wait_s=2.0, seconds=3.0)
    assert plan.keep(100.0) is None and not plan.heard("State: LIFT -> CLIMB") and plan.start_s is None
    assert plan.keep(110.0) is None and plan.heard("[package_recovery] State: CLIMB -> RETURN") and plan.heard_s == 110.0 and plan.start_s == 112.0
    assert not plan.heard("State: CLIMB -> RETURN")  # the first one only: a second pickup's does not move the stretch
    kept = [t for t in (110.5, 111.9, 112.0, 113.5, 114.99, 115.0, 120.0) if plan.keep(t) == "stretch"]
    assert kept == [112.0, 113.5, 114.99]


def test_a_line_heard_before_any_frame_counts_from_the_first_frame():
    plan = frame_saver.Plan("go", wait_s=1.0, seconds=1.0)
    assert plan.heard("go") and plan.heard_s is None and plan.keep(50.0) is None and plan.heard_s == 50.0
    assert plan.keep(51.0) == "stretch" and plan.keep(52.0) is None


def test_outside_the_stretch_one_frame_in_so_many_seconds_is_kept_when_asked():
    plan = frame_saver.Plan("go", wait_s=0.0, seconds=1.0, elsewhere_every_s=1.0)
    stamps = [10.0 + index / 30.0 for index in range(91)]  # three seconds at 30 a second
    assert [round(t, 2) for t in stamps if plan.keep(t) == "elsewhere"] == [10.0, 11.0, 12.0, 13.0]
    assert plan.heard("go") and plan.keep(13.5) == "stretch" and plan.keep(14.2) == "elsewhere" and plan.keep(14.5) is None
    assert frame_saver.Plan("go").keep(1.0) is None  # not asked: nothing outside the stretch


def test_a_frame_is_named_by_its_stamp_so_that_the_folder_sorts_by_time():
    names = [frame_saver.frame_name(t) for t in (9.5, 100.033, 1795526520.222)]
    assert names == ["00000009.500.png", "00000100.033.png", "1795526520.222.png"] and names == sorted(names)


def test_the_settings_are_checked():
    assert frame_saver.check_settings({"after_log": "x"}) == {"after_log": "x", "wait_s": 0.0, "seconds": 10.0, "elsewhere_every_s": None}
    assert frame_saver.check_settings({"after_log": "x", "wait_s": 8, "seconds": 12, "elsewhere_every_s": 1})["elsewhere_every_s"] == 1.0
    for bad in ("x", {}, {"after_log": " "}, {"after_log": "x", "seconds": 0}, {"after_log": "x", "wait_s": -1}, {"after_log": "x", "every": 1}, {"after_log": "x", "seconds": True}):
        with pytest.raises(ValueError):
            frame_saver.check_settings(bad)
    assert frame_saver.wanted({"save_frames": {"after_log": "x"}}) and not frame_saver.wanted({"save_frames": None}) and not frame_saver.wanted({})
    assert frame_saver.main([]) == 2


# --- the scenario keys ---


def test_save_frames_starts_the_saver_beside_the_flight_and_nothing_else_does(tmp_path):
    asking = scenario_with(tmp_path, PICKUP, 'save_frames: {after_log: "State: CLIMB -> RETURN", wait_s: 8, seconds: 12}\n')
    manifest = json.loads((build_run(asking, tmp_path / "asking", variant="on") / "scenario.json").read_text())
    assert manifest["save_frames"] == {"after_log": "State: CLIMB -> RETURN", "wait_s": 8.0, "seconds": 12.0, "elsewhere_every_s": None}
    assert "frame_saver" in events.tools_needed(manifest) and "sim/frame_saver.py" in events.unsupported(manifest, events.tools_needed(manifest) - {"frame_saver"})
    plain = json.loads((build_run(PICKUP, tmp_path / "plain", variant="on") / "scenario.json").read_text())
    assert plain["save_frames"] is None and plain["axis_bars"] is True and "frame_saver" not in events.tools_needed(plain)
    assert '"frame_saver": SIM_DIR / "frame_saver.py"' in (SIM / "runner" / "fly.py").read_text()
    with pytest.raises(BuildError, match="save_frames"):
        build_run(scenario_with(tmp_path, PICKUP, "save_frames: {seconds: 3}\n"), tmp_path / "bad")


def test_axis_bars_false_takes_the_three_bars_from_that_runs_world_only(tmp_path):
    base = BASE_WORLD.read_text()
    assert all(base.count(bar) == 1 for bar in BARS)  # the base world keeps them
    with_bars = (build_run(PICKUP, tmp_path / "with") / "world.sdf").read_text()
    assert all(bar in with_bars for bar in BARS)
    asking = scenario_with(tmp_path, PICKUP, "axis_bars: false\n")
    run = build_run(asking, tmp_path / "without")
    without = (run / "world.sdf").read_text()
    assert not any(bar in without for bar in BARS) and json.loads((run / "scenario.json").read_text())["axis_bars"] is False
    # Nothing else goes: the model, its link and the sensor on it stay, and so does every other line of the world.
    assert '<model name="axes">' in without and '<sensor name="navsat_sensor" type="navsat">' in without
    assert [line for line in without.splitlines() if line not in with_bars.splitlines()] == []
    assert without_axis_bars(with_bars) == without
    with pytest.raises(BuildError, match="axes"):
        without_axis_bars(without)  # no bars left to take
    with pytest.raises(BuildError, match="axis_bars"):
        build_run(scenario_with(tmp_path, PICKUP, "axis_bars: 0\n"), tmp_path / "bad")


def test_only_the_marker_scenario_is_flown_without_the_bars(tmp_path):
    import yaml

    asking = sorted(path.relative_to(SIM / "scenarios").as_posix() for path in (SIM / "scenarios").rglob("*.yaml") if (yaml.safe_load(path.read_text()) or {}).get("axis_bars") is False)
    assert asking == ["recovery/marker_homing.yaml"]  # the tag lies where the bars start; every other scenario flies the base world as it is
    world = (build_run(MARKER, tmp_path / "marker", variant="on") / "world.sdf").read_text()
    assert not any(bar in world for bar in BARS) and "home_tag" in world
    assert not any((yaml.safe_load(path.read_text()) or {}).get("save_frames") for path in (SIM / "scenarios").rglob("*.yaml"))  # a diagnostic: asked for in a copy, not committed
