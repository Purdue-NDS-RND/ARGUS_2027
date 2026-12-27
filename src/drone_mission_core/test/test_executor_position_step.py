"""The executor's side of the position step guard (flag position_step_guard), through the real node class.

With the flag off the executor makes nothing new and the estimator's tracks keep today's rule for a position reset
(one pair of poses at a time, nothing under 0.5 m). With it on, one follower is fed every pose, and the tracks and
what the mission is told move by one and the same shift. rclpy is replaced by the stand-ins of
test_executor_feature_overrides.py.
"""

import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_executor_target_estimator as estimator_tests  # noqa: E402
from test_executor_feature_overrides import FakeNode, executor_module, start  # noqa: E402, F401  (executor_module is a fixture)
from test_executor_target_estimator import BASE, CONTRACT_TOPIC, HEIGHT, MS, POSE_TOPIC, VELOCITY_TOPIC, S, wiring  # noqa: E402, F401  (wiring is a fixture)
from test_position_step import shape_c  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]
RECOVERY = ROOT / "src" / "drone_mission_demo" / "config" / "sequences" / "sim_package_recovery.yaml"
RECOVERY_FLAGS = "use_frame_time_pose,use_target_estimator,use_height_estimator,package_recovery"
GUARD = RECOVERY_FLAGS + ",position_step_guard"
STEP_AT_NS = BASE + 2 * S  # (test_position_step's shapes step at 2 s)


def start_recovery(executor_module, monkeypatch, flags):
    from unittest import mock

    for name in ("std_msgs", "std_msgs.msg"):  # (the recovery's home-height feed)
        monkeypatch.setitem(sys.modules, name, mock.MagicMock())
    node = start(executor_module, monkeypatch, sequence_file=str(RECOVERY), feature_overrides=flags, estimator_detectors=["recovery_cv"])
    node._mavros_state = SimpleNamespace(connected=True, armed=True, mode="GUIDED")  # flying: the guard follows nothing before the vehicle is armed
    return node


def velocity_message(ns, east_mps=0.0, north_mps=0.0):
    return SimpleNamespace(header=SimpleNamespace(stamp=estimator_tests.stamp(ns)), twist=SimpleNamespace(linear=SimpleNamespace(x=east_mps, y=north_mps, z=0.0)))


def fly_the_slide(wiring, node, until_ns, on_tick=None):
    """Poses at 30 Hz from a vehicle standing still, in a frame that steps 5 m north and slides back (shape c)."""
    while wiring.now_ns <= until_ns:
        east, north = shape_c((wiring.now_ns - BASE) / S)
        wiring.callbacks(VELOCITY_TOPIC)[0](velocity_message(wiring.now_ns))
        for callback in wiring.callbacks(POSE_TOPIC):
            callback(estimator_tests.pose_message(wiring.now_ns, east, north))
        if on_tick is not None:
            on_tick()
        wiring.now_ns += 33 * MS


def a_confirmed_bucket(wiring, node, at=(2.0, -1.5)):
    """Three frames of a bucket, seen from the vehicle hovering at the origin: a confirmed track."""
    from drone_mission_core.frame_projection import load_camera
    from drone_mission_core.projection_v2 import pixel_of_ground_point

    from drone_mission_core.target_estimator import plane_height_m

    camera, mount = load_camera("sim_delivery", "sim_iris_downcam")
    up = plane_height_m("bucket")  # the height the estimator places a bucket's detections at
    for index in range(3):
        frame_ns = BASE + (100 + index * 100) * MS
        fly_the_slide(wiring, node, frame_ns + 40 * MS)
        pixel = pixel_of_ground_point(camera, mount, (at[0], at[1], up), (0.0, 0.0, HEIGHT), (0.0, 0.0, 0.0, 1.0))
        wiring.callbacks(estimator_tests.CONTRACT_TOPIC.replace("target_cv", "recovery_cv"))[0](estimator_tests.contract_message(frame_ns, pixel, class_id="bucket"))
    track = node._target_estimator.primary("bucket", wiring.now_ns)
    assert track.state == "CONFIRMED" and (track.east_m, track.north_m) == pytest.approx(at, abs=0.02)
    return track


def test_flag_off_makes_nothing_new_and_the_tracks_keep_the_pair_rule(executor_module, monkeypatch, wiring):
    plain = start(executor_module, monkeypatch)
    assert plain._position_step is None and plain._mission_context.position_step() is None
    assert "drone_mission_core.position_step" not in sys.modules  # flags off, the executor loads what it loaded before
    wiring.subscriptions.clear()
    node = start_recovery(executor_module, monkeypatch, RECOVERY_FLAGS)
    assert node._position_step is None and node._mission_context.position_step() is None
    poses = len(wiring.callbacks(POSE_TOPIC))
    a_confirmed_bucket(wiring, node)
    fly_the_slide(wiring, node, BASE + 6 * S)
    track = node._target_estimator.primary("bucket", wiring.now_ns)
    # Today's rule, at 30 Hz: the 5 m is taken and none of the slide back is (every pair of it is under 0.5 m).
    assert (track.east_m, track.north_m) == pytest.approx((2.0, -1.5 + 4.98), abs=0.03)
    assert node._target_estimator.counters["position resets"] == 1 and "position shifts followed" not in node._target_estimator.counters
    assert poses == 3  # the executor's own, the pose history's and the estimator's


def test_flag_on_the_tracks_and_what_the_mission_is_told_move_by_one_and_the_same_shift(executor_module, monkeypatch, wiring):
    node = start_recovery(executor_module, monkeypatch, GUARD)
    guard, context = node._position_step, node._mission_context
    assert guard is not None and len(wiring.callbacks(POSE_TOPIC)) == 4  # the executor's own, the pose history's, the guard's, and the estimator's (which stands by while the guard follows)
    assert context.position_step().shift == (0.0, 0.0) and context.position_step().steps == 0
    a_confirmed_bucket(wiring, node)
    seen = []

    def on_tick():
        state = context.position_step()
        track = node._target_estimator.primary("bucket", wiring.now_ns)
        seen.append((state, (track.east_m - 2.0, track.north_m + 1.5)))

    fly_the_slide(wiring, node, BASE + 8 * S, on_tick)
    for state, moved in seen:  # at every tick, through the step and the slide
        assert moved == pytest.approx(state.shift, abs=0.02)
    last = seen[-1][0]
    assert last.shift == pytest.approx((0.0, -0.37), abs=0.03) and last.steps == 1 and not last.hold and not last.lost
    assert any(state.following for state, _moved in seen) and node._target_estimator.counters["position shifts followed"] > 20
    assert "position resets" not in {key for key, count in node._target_estimator.counters.items() if count} or node._target_estimator.counters["position resets"] == 0
    # A frame taken before the step and handled after it lands on the track, not 5 m from it.
    assert node._target_estimator.totals.rejected == 0


def test_the_mission_is_told_of_the_pose_it_is_about_to_use_even_before_the_guards_own_callback_has_had_it(executor_module, monkeypatch, wiring):
    node = start_recovery(executor_module, monkeypatch, GUARD)
    context = node._mission_context
    fly_the_slide(wiring, node, STEP_AT_NS - 60 * MS)
    assert 0 < STEP_AT_NS - (wiring.now_ns - 33 * MS) < 120 * MS  # the last pose given is within a pair's reach of the step's
    # The step's pose has reached the executor's own callback and the pose history, and the tick runs before the guard's.
    wiring.now_ns = STEP_AT_NS
    executor_callback, history_callback, _guard_callback, _estimator_callback = wiring.callbacks(POSE_TOPIC)
    message = estimator_tests.pose_message(STEP_AT_NS, 0.0, 5.0)
    wiring.callbacks(VELOCITY_TOPIC)[0](velocity_message(STEP_AT_NS))
    executor_callback(message)
    history_callback(message)
    state = context.position_step()
    assert state.shift == pytest.approx((0.0, 5.0), abs=0.01) and state.hold and state.steps == 1
    _guard_callback(message)  # and when its own callback comes, the pose is not counted again
    assert context.position_step().shift == pytest.approx((0.0, 5.0), abs=0.01)


def test_the_flag_needs_the_recovery_mission_and_every_shipped_sequence_has_it_off(executor_module, monkeypatch, wiring):
    import yaml

    with pytest.raises(ValueError, match="position_step_guard requires package_recovery"):
        start(executor_module, monkeypatch, sequence_file=str(RECOVERY), feature_overrides="position_step_guard")
    declared = []
    for path in sorted((ROOT / "src" / "drone_mission_demo" / "config" / "sequences").glob("*.yaml")):
        flags = yaml.safe_load(path.read_text())["mission_sequence"]["features"]
        assert flags.get("position_step_guard", False) is False, path.name
        declared += [path.name] if "position_step_guard" in flags else []
    assert declared == ["sim_package_recovery.yaml"]  # declared where the recovery mission is, and nowhere on
    for path in sorted((ROOT / "profiles").glob("*.yaml")):
        assert "position_step_guard" not in path.read_text(), path.name


def test_a_fault_inside_the_guard_is_said_and_the_frame_is_then_not_followed(executor_module, monkeypatch, wiring):
    node = start_recovery(executor_module, monkeypatch, GUARD)
    fly_the_slide(wiring, node, BASE + 1 * S)
    monkeypatch.setattr(node._position_step.follower, "add", lambda *_: 1 / 0)
    for callback in wiring.callbacks(POSE_TOPIC):
        callback(estimator_tests.pose_message(wiring.now_ns))
    state = node._mission_context.position_step()
    assert state.lost and "ZeroDivisionError" in state.lost
    assert any("Position step guard" in str(call) for call in node.logger.error.call_args_list)
    # From here the estimator looks for resets itself again, by the pair rule: a 3 m step in one pair is one.
    feed = node._target_estimator
    assert feed.counters["position resets"] == 0
    for north in (0.0, 0.0, 3.0, 3.0):
        wiring.now_ns += 33 * MS
        wiring.callbacks(VELOCITY_TOPIC)[0](velocity_message(wiring.now_ns))
        for callback in wiring.callbacks(POSE_TOPIC):
            callback(estimator_tests.pose_message(wiring.now_ns, 0.0, north))
    assert feed.counters["position resets"] == 1 and feed.counters["position step guard lost: back to the pair rule"] == 1


def test_on_the_ground_before_arming_nothing_is_followed(executor_module, monkeypatch, wiring):
    node = start_recovery(executor_module, monkeypatch, GUARD)
    node._mavros_state = SimpleNamespace(connected=True, armed=False, mode="GUIDED")
    fly_the_slide(wiring, node, BASE + 6 * S)
    assert node._mission_context.position_step() == node._position_step.state(wiring.now_ns)
    assert node._mission_context.position_step().steps == 0 and node._mission_context.position_step().shift == (0.0, 0.0)


def test_the_holds_attitude_setpoint_leans_as_asked_does_not_climb_and_replaces_every_other_setpoint(executor_module, monkeypatch, wiring):
    from drone_mission_core.position_step import lean_of, lean_quaternion

    node = start_recovery(executor_module, monkeypatch, GUARD)
    context = node._mission_context
    context.set_local_position_setpoint(1.0, 2.0, 3.0)
    context.set_attitude_lean_setpoint(1.0, -2.0, yaw_deg=90.0)
    sent = node._managed_attitude_setpoint
    orientation = (sent.orientation.x, sent.orientation.y, sent.orientation.z, sent.orientation.w)
    assert orientation == pytest.approx(lean_quaternion(1.0, -2.0, 1.5707963267948966)) and lean_of(orientation) == pytest.approx((1.0, -2.0))
    assert sent.thrust == 0.5  # no climb, as ArduCopter's Guided mode reads an attitude target's thrust
    assert context._managed_local_setpoint is None and node._managed_global_setpoint is None and node._managed_local_velocity_setpoint is None
    context.set_local_position_setpoint(1.0, 2.0, 3.0)  # and the point, given back, replaces it
    assert node._managed_attitude_setpoint is None and context._managed_local_setpoint is not None
