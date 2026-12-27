"""A dataflash log through the position step follower (sim/step_replay.py), on logs built here byte by byte."""

import json
import struct
import sys
from pathlib import Path

SIM = Path(__file__).resolve().parents[1]
REPO = SIM.parent
sys.path[:0] = [str(SIM), str(SIM / "test"), str(REPO / "tools" / "test")]

import step_replay  # noqa: E402
import test_dataflash_params as logs  # noqa: E402
import test_ekf_log as log_test  # noqa: E402

HEAD = log_test.HEAD
PSCN_FMT = logs.fmt(40, "PSCN", "Qfffffffff", "TimeUS,DPN,TPN,PN,DVN,TVN,VN,DAN,TAN,AN")
PSCE_FMT = logs.fmt(41, "PSCE", "Qfffffffff", "TimeUS,DPE,TPE,PE,DVE,TVE,VE,DAE,TAE,AE")

SLIDE = [(0.0, 4.98), (0.1, 4.98), (0.2, 4.05), (0.3, 2.62), (0.4, 1.65), (0.5, 0.99), (0.6, 0.53), (0.7, 0.20), (0.8, 0.01), (0.9, -0.14), (1.0, -0.24), (1.1, -0.31), (1.2, -0.35), (1.3, -0.37)]  # fmt: skip


def slide(since):
    """EKF3's slide, as in the logs: 5 m north in one sample and back over 0.8 s, 0.37 m past where it began; then back
    toward the truth at 0.11 m/s for two seconds, and the last 0.15 m at 0.03 m/s."""
    if since < 0.0:
        return 0.0
    for (t0, a), (t1, b) in zip(SLIDE, SLIDE[1:]):
        if since < t1:
            return a + (b - a) * (since - t0) / (t1 - t0)
    return min(0.0, max(-0.37 + 0.11 * (since - 1.3), -0.15 + 0.03 * (since - 3.3)))


def flown(t, north, east, vn, ve):
    row = HEAD + bytes([40]) + struct.pack("<Qfffffffff", int(t * 1e6), 0.0, north, north, 0.0, vn, vn, 0.0, 0.0, 0.0)
    return row + HEAD + bytes([41]) + struct.pack("<Qfffffffff", int(t * 1e6), 0.0, east, east, 0.0, ve, ve, 0.0, 0.0, 0.0)


def flight(tmp_path, name, offset_north, fault=(20.0, 30.0), seconds=60.0, speed_east=1.0):
    """A vehicle going east at a steady speed; the position it flies on stands `offset_north(t)` north of the simulator's."""
    events = []
    for index in range(int(seconds * 10)):
        t = index * 0.1
        east = speed_east * t
        events.append(flown(t, 8.0 + offset_north(t), east, 0.0, speed_east))
        events.append(log_test.sim2(t, 8.0, east, -5.0, ve=speed_east))
    if fault is not None:
        events += [log_test.parm_at(fault[0], "SIM_GPS_GLITCH_X", 5.0e-5), log_test.parm_at(fault[1], "SIM_GPS_GLITCH_X", 0.0)]
    head = log_test.FORMATS + [PSCN_FMT, PSCE_FMT, logs.msg("ArduCopter V4.6.3 (92b0cd78)"), logs.parm("AHRS_EKF_TYPE", 3.0), logs.parm("SIM_GPS_GLITCH_X", 0.0)]
    path = tmp_path / name
    path.write_bytes(b"".join(head + sorted(events, key=lambda part: struct.unpack_from("<Q", part, 3)[0])))
    return path


def test_a_slide_as_a_glitch_ends_is_followed_back_where_the_pair_rule_keeps_most_of_a_metre(tmp_path):
    report = step_replay.replay_log(flight(tmp_path, "slide.BIN", lambda t: slide(t - 29.9)))
    assert report["ahrs_ekf_type"] == 3 and report["rate_hz"] == 10.0 and report["faults"] == [[20.0, 30.0]]
    (step,) = report["steps"]
    assert step["began_s"] == 29.9 and step["in_a_gps_fault"] and step["largest_m"] == 4.98
    assert abs(step["followed_en"][1] - step["really_en"][1]) <= 0.05 and step["apart_m"] <= 0.05 and abs(step["followed_en"][0]) <= 0.01
    assert -0.2 <= step["followed_en"][1] <= -0.1  # the slide, and the creep back for as long as it stood out
    assert step["pair_rule_en"][1] > 0.9  # 4.98 less the pairs of the slide over 0.5 m: what one-pair-at-a-time keeps at 10 Hz
    assert report["drifted_after_m"] <= 0.2 and not report["problems"] and report["missed_s"] == []
    # (the frame went on creeping back to the truth after the step was at rest: that is the drift, and it is not followed)
    assert abs(report["really_at_the_end_en"][1]) <= 0.01 and report["followed_in_all_en"] == step["followed_en"]


def test_a_step_that_stays_and_goes_back_is_two_steps_and_nothing_in_all(tmp_path):
    report = step_replay.replay_log(flight(tmp_path, "stays.BIN", lambda t: 10.0 if 29.9 <= t < 45.0 else 0.0, fault=(20.0, 35.0)))
    first, second = report["steps"]
    assert first["followed_en"] == [0.0, 10.0] and second["followed_en"] == [0.0, -10.0] and second["in_a_gps_fault"]  # the second, 10 s after the fault's end: EKF3 still coming back
    assert report["followed_in_all_en"] == [0.0, 0.0] and not report["problems"] and report["drifted_after_m"] <= 0.01


def test_a_step_outside_any_gps_fault_and_one_followed_wrongly_are_problems_and_exit_1(tmp_path, capsys):
    outside = flight(tmp_path, "outside.BIN", lambda t: 3.0 if t >= 52.0 else 0.0)
    clean = flight(tmp_path, "clean.BIN", lambda t: 0.0)
    assert step_replay.main([str(clean)]) == 0
    assert "| clean.BIN | 3 | none |" in capsys.readouterr().out
    assert step_replay.main([str(outside), "--json", str(tmp_path / "out.json")]) == 1
    said = capsys.readouterr().out
    assert "PROBLEM outside.BIN: a step began at 52.0 s, outside any GPS fault" in said and "| **no** |" in said
    assert json.loads((tmp_path / "out.json").read_text())[0]["steps"][0]["followed_en"] == [0.0, 3.0]
    # A flight whose reported velocity carries the step with it (so nothing is unexplained) is followed wrongly: said.
    flown_samples, truth, faults, _estimator = step_replay.read_flight(flight(tmp_path, "slide.BIN", lambda t: slide(t - 29.9)))
    lying = [(t, east, north, ve, vn + (-3.0 if 30.1 <= t <= 30.6 else 0.0)) for t, east, north, ve, vn in flown_samples]
    report = step_replay.replay(lying, truth, faults)
    assert any("from what the position really stepped" in problem for problem in report["problems"])


def test_a_real_step_nothing_followed_a_shift_that_ends_wide_and_a_step_with_no_truth_are_problems(tmp_path):
    # The position comes 0.9 m off the simulator's in half a second, never 0.5 m in one pair: nothing is followed, and it is said.
    crept = step_replay.replay_log(flight(tmp_path, "crept.BIN", lambda t: min(0.9, max(0.0, 1.8 * (t - 29.0)))))
    assert crept["steps"] == [] and crept["missed_s"] and any("really stepped at" in problem and "nothing was followed" in problem for problem in crept["problems"])
    # A step followed rightly, after which the position walks 0.6 m on, slowly: at the log's end the shift is wide of it.
    walked = step_replay.replay_log(flight(tmp_path, "walked.BIN", lambda t: 0.0 if t < 29.9 else 5.0 + min(0.6, 0.04 * max(0.0, t - 35.0))))
    assert walked["steps"][0]["apart_m"] <= 0.05 and any("at the log's end" in problem for problem in walked["problems"])
    # No simulator position in the log: a step is followed, and there is nothing to hold it against.
    samples, _truth, faults, _estimator = step_replay.read_flight(flight(tmp_path, "stays.BIN", lambda t: 10.0 if t >= 29.9 else 0.0))
    blind = step_replay.replay(samples, [], faults)
    assert blind["steps"][0]["followed_en"] == [0.0, 10.0] and blind["steps"][0]["apart_m"] is None
    assert any("no simulator position" in problem for problem in blind["problems"])
    # ...and with no step followed either, a log with nothing to compare against has still shown nothing.
    still, _truth, faults, _estimator = step_replay.read_flight(flight(tmp_path, "still.BIN", lambda t: 0.0))
    assert step_replay.replay(still, [], faults)["problems"] == ["no simulator position at the log's ends to hold the shift followed in all against"]


def test_a_log_without_the_position_controllers_record_says_so(tmp_path):
    report = step_replay.replay_log(log_test.write_log(tmp_path / "empty.BIN", [log_test.sim2(1.0, 0.0, 0.0, 0.0)], ekf_type=3.0))
    assert report["steps"] == [] and report["problems"] == ["no PSCN and PSCE in the log"]
