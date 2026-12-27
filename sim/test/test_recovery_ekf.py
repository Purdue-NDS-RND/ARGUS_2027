"""One row per recovery flight, from its run folder and its dataflash log (sim/recovery_ekf.py), on a flight built here."""

import json
import struct
import sys
from pathlib import Path

SIM = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(SIM), str(SIM / "test")]

import recovery_ekf  # noqa: E402
import test_ekf_log as log_test  # noqa: E402

WALL_0 = 1798335000.0  # the wall clock when the sim clock read 0
RATE = 0.5  # sim seconds per wall second: the sim ran at half speed
LOG_AHEAD_S = 2.0  # the dataflash clock reads this much more than the sim clock


def wall(sim_s):
    return WALL_0 + sim_s / RATE


def state_line(sim_s, before, after):
    return f"[mission_executor-2] [INFO] [{wall(sim_s):.9f}] [mission_executor]: [package_recovery] State: {before} -> {after}\n"


def estimate_error(sim_s):
    """How far north of the truth the position flown on is, by sim time.

    0.1 m, but: growing from 0.30 to 0.55 m through CONE_DESCENT (30 to 55 s) and nowhere else, 5 m for 0.2 s as the
    glitch ends, and 0.2 m in the second before the bucket is let go at 80 s and at no other time. A window read a
    second or two off the sim clock gets other numbers."""
    if 60.0 <= sim_s < 60.2:
        return 5.0
    if 30.0 <= sim_s < 55.0:
        return 0.3 + (sim_s - 30.0) * 0.01
    return 0.2 if 79.0 <= sim_s <= 80.0 else 0.1


def message_at(log_s, text):
    """One of ArduPilot's own lines (MSG) in the dataflash log."""
    return log_test.HEAD + bytes([91]) + struct.pack("<Q64s", int(log_s * 1e6), text.encode())


def true_north(sim_s, kicked):
    """Where the vehicle really is, metres north: still, or (kicked) 1.4 m out and back in the 4 s after the jump at 60 s."""
    if not kicked or not 60.0 <= sim_s <= 64.0:
        return 0.0
    return 1.4 * (1.0 - abs(sim_s - 62.0) / 2.0)


def flight_folder(tmp_path, states=None, released=True, estimator="ekf3", side_check=None, flow_type=5.0, glitch=True, log_rate=1.0, kicked=False, lane_switch_s=(50.1,)):
    run = tmp_path / "suite" / "runs" / "recovery-gate_pickup-s3-on"
    run.mkdir(parents=True)
    logs = tmp_path / "logs"
    logs.mkdir()
    def log_s(sim_s):  # the dataflash clock at a sim time; `log_rate` other than 1 is a log whose clock runs at another rate
        return sim_s * log_rate + LOG_AHEAD_S

    events = [log_test.parm_at(log_s(50.0), "SIM_GPS_GLITCH_X", 4.5e-5), log_test.parm_at(log_s(60.0), "SIM_GPS_GLITCH_X", 0.0)] if glitch else []
    events += [message_at(log_s(at), "EKF3 lane switch 1") for at in lane_switch_s] + [message_at(log_s(20.0), "EKF3 lane switch 0"), message_at(log_s(51.3), "GPS Glitch or Compass error")]
    if flow_type is not None:
        events.append(log_test.parm_at(0.0, "FLOW_TYPE", flow_type))
    for step in range(0, 1000):
        sim_s = step * 0.1
        north = true_north(sim_s, kicked)
        events += [log_test.sim(log_s(sim_s), north, 0.0), log_test.pos(log_s(sim_s), north + estimate_error(sim_s), 0.0)]
        if step % 5 == 0:
            events.append(log_test.xkfs(log_s(sim_s), 0))
    log_test.write_log(logs / "00000080.BIN", events, ekf_type=3.0 if estimator == "ekf3" else 10.0)
    states = states or [(30.0, "CENTRE", "CONE_DESCENT"), (55.0, "CONE_DESCENT", "ENGAGE"), (57.0, "ENGAGE", "LIFT"), (65.0, "LIFT", "RETURN"), (70.0, "RETURN", "SET_DOWN"), (82.0, "SET_DOWN", "CLEAR")]
    (run / "launch.log").write_text("[INFO] [launch]: starting\n" + "".join(state_line(*item) for item in states))
    trace = [{"t": float(sim_s), "event": "clock", "wall": wall(sim_s)} for sim_s in range(0, 101, 5)]
    if released:
        trace.append({"t": 80.0, "event": "release", "fake": False, "what": "payload bridge: bucket let go", "source": "payload_bridge"})
    (run / "trace.jsonl").write_text("".join(json.dumps(item) + "\n" for item in trace))
    # A change of another kind comes first, as a scenario with a mode event would have it: the clock is not set by it.
    gps_changes = [{"t": 20.0, "event": "mode", "what": "on"}, {"t": 50.0, "event": "glitch", "what": "on", "set": {"SIM_GPS_GLITCH_X": 4.5e-5}}, {"t": 60.0, "event": "glitch", "what": "off", "set": {"SIM_GPS_GLITCH_X": 0.0}}]
    (run / "gps_events.json").write_text(json.dumps({"passed": True, "problems": [], "changes": gps_changes if glitch else []}))
    (run / "ekf_readback.json").write_text(json.dumps({"asked": estimator, "logs": ["00000080.BIN"], "ahrs_ekf_type": [3 if estimator == "ekf3" else 10], "matches": True, "problem": ""}))
    result = {"scenario": "recovery/gate_pickup", "seed": 3, "variant": "on", "estimator": estimator, "status": "OK", "reason": "", "points": 19.99, "base_points": 15.99, "time_check": {"passed": True, "problems": []}, "rate_check": None}
    if side_check:
        result.update(side_check)
    (run / "result.json").write_text(json.dumps(result))
    details = {"lifted": True, "released": released, "release_height_m": 0.02, "released_high": False, "distance_m": 0.012 if released else None, "ended_safely": True}
    (run / "score.json").write_text(json.dumps({"mission": "recovery", "points": 19.99, "base_points": 15.99, "details": details, "settings": {"max_release_height_m": 1.83}}))
    return run, logs


def test_a_flights_row_has_its_result_its_sources_and_ekf3_against_the_truth_by_phase(tmp_path):
    run, logs = flight_folder(tmp_path)
    row = recovery_ekf.flight_row(run, logs)
    assert (row["scenario"], row["seed"], row["estimator"], row["status"], row["points"], row["base_points"]) == ("recovery/gate_pickup", 3, "ekf3", "OK", 19.99, 15.99)
    assert row["set_down_from_return_m"] == 0.012 and row["released_high"] is False and row["ended_safely"] is True
    assert (row["log"], row["ahrs_ekf_type"], row["flow_type"], row["source_sets"], row["flow_samples"]) == ("00000080.BIN", 3, 5, [1], 0)
    # The dataflash clock is found from the first GPS change: 2 s ahead of the sim's.
    assert abs(row["log_ahead_s"] - LOG_AHEAD_S) < 0.01
    assert abs(row["clock_drift_s"]) < 0.01 and row["problem"] == ""
    # The descent is the time in CONE_DESCENT, 30 to 55 s of sim time: 0.30 m growing to 0.55 m. Read on the log's clock
    # without the 2 s, it would be 0.1 m for its first 2 s and stop at 0.53 m.
    assert row["descents"] == 1 and abs(row["descent"]["median_m"] - 0.425) < 0.006 and abs(row["descent"]["max_m"] - 0.55) < 0.006 and 245 <= row["descent"]["samples"] <= 255
    # At the set-down: the second before the bucket was let go, at 80 s.
    assert abs(row["set_down_m"] - 0.2) < 0.006
    assert row["lost_target"] == 0 and row["failed_checks"] == []


def test_with_no_gps_change_to_set_the_logs_clock_by_no_distance_is_given(tmp_path):
    run, logs = flight_folder(tmp_path, glitch=False)
    row = recovery_ekf.flight_row(run, logs)
    assert row["log_ahead_s"] is None and row["descent"] is None and row["set_down_m"] is None and row["faults"] == []
    assert "clock" in row["problem"] and row["descents"] == 1 and row["flow_type"] == 5
    assert "clock" in recovery_ekf.render([row])


def test_a_log_whose_clock_does_not_keep_the_sims_rate_is_said(tmp_path):
    run, logs = flight_folder(tmp_path, log_rate=1.1)
    row = recovery_ekf.flight_row(run, logs)
    assert abs(row["clock_drift_s"] - 1.0) < 0.01 and "drift" in row["problem"]


def test_the_row_says_whether_the_position_jumped_in_the_fault_or_after_it_and_what_the_mission_was_doing(tmp_path):
    run, logs = flight_folder(tmp_path)
    fault = recovery_ekf.flight_row(run, logs)["faults"][0]
    assert fault["verdict"] == "jumped" and fault["when"] == "as it ended" and abs(fault["jump_after_s"] - 10.0) < 0.15
    assert abs(fault["largest_step_m"] - 4.9) < 0.01 and abs(fault["off_for_s"] - 0.2) < 0.11
    assert fault["state_when_it_began"] == "CONE_DESCENT" and fault["state_at_the_jump"] == "LIFT"
    assert abs(fault["began_sim_s"] - 50.0) < 0.01


def test_the_row_says_how_far_the_vehicle_itself_moved_after_the_jump(tmp_path):
    still = recovery_ekf.flight_row(*flight_folder(tmp_path / "still"))["faults"][0]
    assert still["vehicle_moved_after_jump_m"] < 0.02 and still["vehicle_moved_before_jump_m"] < 0.02
    kicked = recovery_ekf.flight_row(*flight_folder(tmp_path / "kicked", kicked=True))["faults"][0]
    assert abs(kicked["vehicle_moved_after_jump_m"] - 1.4) < 0.03 and kicked["vehicle_moved_before_jump_m"] < 0.02
    assert "the vehicle itself moved 1.4" in recovery_ekf.fault_text(kicked)


def test_the_row_says_when_ekf3_switched_lanes_in_the_fault(tmp_path):
    """A lane switch as the fault begins, one as the rejected fix times out, or none: the three behave differently."""
    early = recovery_ekf.flight_row(*flight_folder(tmp_path / "early"))["faults"][0]
    assert [round(at, 1) for at in early["lane_switches_s"]] == [0.1]  # the one at 20 s was before the fault
    assert "EKF3 switched lanes 0.1 s after it began" in recovery_ekf.fault_text(early)
    late = recovery_ekf.flight_row(*flight_folder(tmp_path / "late", lane_switch_s=(59.9,)))["faults"][0]
    assert [round(at, 1) for at in late["lane_switches_s"]] == [9.9] and "switched lanes 9.9 s after" in recovery_ekf.fault_text(late)
    none = recovery_ekf.flight_row(*flight_folder(tmp_path / "none", lane_switch_s=()))["faults"][0]
    assert none["lane_switches_s"] == [] and "no lane switch" in recovery_ekf.fault_text(none)


def test_a_jump_inside_the_fault_and_one_well_after_it_are_told_apart():
    assert recovery_ekf.when_it_jumped(None, 10.0) == "no"
    assert recovery_ekf.when_it_jumped(3.0, 10.0) == "during"
    assert recovery_ekf.when_it_jumped(10.1, 10.0) == "as it ended"
    assert recovery_ekf.when_it_jumped(14.0, 10.0) == "after"


def test_two_descents_and_a_lost_target_are_counted(tmp_path):
    states = [(30.0, "CENTRE", "CONE_DESCENT"), (40.0, "CONE_DESCENT", "LOST_TARGET"), (44.0, "LOST_TARGET", "APPROACH"), (46.0, "APPROACH", "CONE_DESCENT"), (55.0, "CONE_DESCENT", "ENGAGE"), (70.0, "ENGAGE", "SET_DOWN")]
    run, logs = flight_folder(tmp_path, states=states)
    row = recovery_ekf.flight_row(run, logs)
    assert row["descents"] == 2 and row["lost_target"] == 1
    assert 185 <= row["descent"]["samples"] <= 195  # 30 to 40 s and 46 to 55 s


def test_a_descent_the_mission_never_left_runs_to_the_end_of_the_log(tmp_path):
    """A flight that ends in CONE_DESCENT: the log's last second is the descent's, on the sim's clock, not the log's."""
    run, logs = flight_folder(tmp_path, states=[(30.0, "CENTRE", "CONE_DESCENT")], released=False)
    row = recovery_ekf.flight_row(run, logs)
    assert row["descents"] == 1 and 695 <= row["descent"]["samples"] <= 701  # 30 s to the log's end at 99.9 s, ten samples a second


def test_a_flight_that_never_let_go_has_no_set_down(tmp_path):
    run, logs = flight_folder(tmp_path, released=False)
    row = recovery_ekf.flight_row(run, logs)
    assert row["set_down_m"] is None and row["set_down_from_return_m"] is None and row["descent"] is not None


def test_a_failed_side_check_is_named_with_what_it_said(tmp_path):
    check = {"height_check": {"passed": False, "problems": ["p95 0.14 m from the truth, over the 0.10 m limit"]}, "gps_events": {"passed": True, "problems": []}}
    run, logs = flight_folder(tmp_path, side_check=check)
    assert recovery_ekf.flight_row(run, logs)["failed_checks"] == ["height_check: p95 0.14 m from the truth, over the 0.10 m limit"]


def test_checks_that_report_in_other_shapes_are_named_too(tmp_path):
    check = {
        "status": "FAIL",
        "reason": "the mission's log has no line with: GPS step found",
        "expect_log": {"wanted": ["GPS step found", "source set 1"], "missing": ["GPS step found"]},
        "forbid_log": {"unwanted": ["asked for LAND"], "found": ["asked for LAND"]},
        "preflight_check": {"passed": False, "problem": "the fence was not uploaded"},
        "failsafes": [{"t": 61.0, "what": "EKF failsafe"}],
        "fence_breaches": [{"t": 70.0, "by_m": 1.2}],
    }
    run, logs = flight_folder(tmp_path, side_check=check)
    row = recovery_ekf.flight_row(run, logs)
    assert row["failed_checks"] == [
        "preflight_check: the fence was not uploaded",
        "expect_log: no line with: GPS step found",
        "forbid_log: a line it must not have: asked for LAND",
        'failsafes: 1 ({"t": 61.0, "what": "EKF failsafe"})',
        'fence_breaches: 1 ({"by_m": 1.2, "t": 70.0})',
    ]
    assert "| FAIL: the mission's log has no line with: GPS step found |" in recovery_ekf.render([row])


def test_a_flight_with_no_log_still_has_a_row(tmp_path):
    run, logs = flight_folder(tmp_path)
    (logs / "00000080.BIN").unlink()
    row = recovery_ekf.flight_row(run, logs)
    assert row["status"] == "OK" and row["ahrs_ekf_type"] is None and row["descent"] is None and row["faults"] == [] and "00000080.BIN" in row["problem"]
    assert "00000080.BIN" in recovery_ekf.render([row]).splitlines()[-1].split("|")[-2]  # the last column says what could not be read


def test_the_command_line_prints_a_table_and_writes_the_rows(tmp_path, capsys):
    run, logs = flight_folder(tmp_path)
    out = tmp_path / "rows.json"
    assert recovery_ekf.main([str(run.parents[1]), "--logs", str(logs), "--json", str(out)]) == 0
    printed = capsys.readouterr().out
    assert "| recovery/gate_pickup | 3 | OK | 19.99 | 0.012 |" in printed and "| 3 | 5 | 1 | 0 |" in printed and " m as it ended (10.0 s after it began, in LIFT), off for 0.2 s" in printed  # the step is 4.9 m, to the log's 1 cm of latitude
    assert json.loads(out.read_text())["flights"][0]["log"] == "00000080.BIN"
