"""Flights with the position step guard on, one row each (sim/step_guard_flights.py), on a flight built here."""

import json
import struct
import sys
from pathlib import Path

SIM = Path(__file__).resolve().parents[1]
REPO = SIM.parent
sys.path[:0] = [str(SIM), str(SIM / "test"), str(REPO / "tools" / "test")]

import step_guard_flights  # noqa: E402
import test_dataflash_params as logs  # noqa: E402
import test_ekf_log as log_test  # noqa: E402
import test_recovery_ekf as flight_test  # noqa: E402
import test_step_replay as replay_test  # noqa: E402

AHEAD_S = 2.0  # the dataflash clock reads this much more than the sim clock
STEP_SIM_S = 60.0


def said(sim_s, text):
    return f"[mission_executor-2] [WARN] [{flight_test.wall(sim_s):.9f}] [mission_executor]: [package_recovery] {text}\n"


def flight_folder(tmp_path, step_north=10.0, kicked_m=0.0, guard_says=((0.0, 10.0),), fault=True, bucket_m=0.05, name="recovery-guard_gps_step-s1-on"):
    """A hover; the local position steps `step_north` at 60 s of sim time (10 s into a GPS fault) and stays. The vehicle
    itself goes `kicked_m` north and back in the 4 s after. The mission's log has a "followed" line for each of `guard_says`."""
    run = tmp_path / "suite" / "runs" / name
    run.mkdir(parents=True)
    folder = tmp_path / "logs"
    folder.mkdir(exist_ok=True)
    events = []
    for index in range(1000):
        sim_s = index * 0.1
        t = sim_s + AHEAD_S
        true_north = kicked_m * max(0.0, 1.0 - abs(sim_s - STEP_SIM_S - 2.0) / 2.0)
        flown_north = true_north + (step_north if sim_s >= STEP_SIM_S else 0.0)
        events += [replay_test.flown(t, flown_north, 0.0, 0.0, 0.0), log_test.sim2(t, true_north, 0.0, -5.0), log_test.sim(t, true_north, 0.0), log_test.pos(t, flown_north, 0.0)]
    if fault:
        events += [log_test.parm_at(50.0 + AHEAD_S, "SIM_GPS_GLITCH_X", 9.0e-5), log_test.parm_at(110.0 + AHEAD_S, "SIM_GPS_GLITCH_X", 0.0)]
    head = log_test.FORMATS + [replay_test.PSCN_FMT, replay_test.PSCE_FMT, logs.msg("ArduCopter V4.6.3 (92b0cd78)"), logs.parm("AHRS_EKF_TYPE", 3.0), logs.parm("SIM_GPS_GLITCH_X", 0.0), logs.parm("FLOW_TYPE", 5.0)]
    (folder / f"{name}.BIN").write_bytes(b"".join(head + sorted(events, key=lambda part: struct.unpack_from("<Q", part, 3)[0])))
    text = flight_test.state_line(30.0, "CENTRE", "CONE_DESCENT") + flight_test.state_line(55.0, "CONE_DESCENT", "VERIFY_ATTACH")
    total = [0.0, 0.0]
    for index, (east, north) in enumerate(guard_says):
        total = [total[0] + east, total[1] + north]
        text += said(STEP_SIM_S + 1.0 + index, f"position step followed: the local frame moved east {east:+.2f} m, north {north:+.2f} m (in all east {total[0]:+.2f} m, north {total[1]:+.2f} m); holding a second more")
    (run / "launch.log").write_text(text)
    (run / "trace.jsonl").write_text("".join(json.dumps({"t": float(sim_s), "event": "clock", "wall": flight_test.wall(sim_s)}) + "\n" for sim_s in range(0, 101, 5)))
    changes = [{"t": 50.0, "event": "glitch", "what": "on", "set": {"SIM_GPS_GLITCH_X": 9.0e-5}}, {"t": 110.0, "event": "glitch", "what": "off", "set": {"SIM_GPS_GLITCH_X": 0.0}}] if fault else []
    (run / "gps_events.json").write_text(json.dumps({"passed": True, "problems": [], "changes": changes}))
    (run / "ekf_readback.json").write_text(json.dumps({"asked": "ekf3", "logs": [f"{name}.BIN"], "ahrs_ekf_type": [3], "matches": True, "problem": ""}))
    (run / "result.json").write_text(json.dumps({"scenario": "guard_gps_step", "seed": 1, "variant": "on", "estimator": "ekf3", "status": "OK", "reason": "", "points": 19.9, "base_points": 15.9}))
    (run / "score.json").write_text(json.dumps({"mission": "recovery", "points": 19.9, "details": {"distance_m": bucket_m, "ended_safely": True}, "settings": {}}))
    return run, folder


def test_a_step_held_through_meets_the_mark_and_the_row_has_the_real_step_beside_the_missions(tmp_path):
    run, folder = flight_folder(tmp_path)
    item = step_guard_flights.flight(run, folder)
    (step,) = item["steps"]
    assert step["state"] == "VERIFY_ATTACH" and step["in_a_gps_fault"] and step["largest_m"] == 10.0
    assert step["really_en"] == [0.0, 10.0] and step["mission_followed_en"] == [0.0, 10.0] and step["apart_m"] == 0.0
    assert step["vehicle_moved_after_m"] < 0.02 and step["vehicle_moved_before_m"] < 0.02
    assert item["mark"] == {"flew": True, "moved": True, "bucket": True, "quiet": None} and not item["problems"] and item["gps_faults"] == 1
    assert (step["top_speed_mps"], step["height_m"], step["largest_lean_deg"], step["slid"]) == (0.0, 0.0, None, False)  # (this log has no ATT)
    table = step_guard_flights.render([item])
    assert "| guard_gps_step | 1 | OK | 19.90 | 0.050 | VERIFY_ATTACH, 10.00 | +0.00, +10.00 | +0.00, +10.00 | 0.00 | 0.00 / 0.00 | 0.00, n/a, 0.0 |" in table
    assert "**met**: no crash; **met**: moved at most 0.3 m; **met**: bucket within 0.5 m" in table and "MISSED" not in table


def test_a_vehicle_that_went_with_the_step_or_a_bucket_set_down_wide_misses_the_mark(tmp_path, capsys):
    run, folder = flight_folder(tmp_path, kicked_m=1.4, bucket_m=9.97, guard_says=())
    item = step_guard_flights.flight(run, folder)
    assert abs(item["steps"][0]["vehicle_moved_after_m"] - 1.4) < 0.08 and item["steps"][0]["mission_followed_en"] is None
    assert item["mark"] == {"flew": True, "moved": False, "bucket": False, "quiet": None}
    assert item["problems"] == ["the log has 1 step(s) of the local position and the mission followed 0"]
    assert step_guard_flights.main([str(run.parent.parent), "--logs", str(folder), "--json", str(tmp_path / "out.json")]) == 0
    printed = capsys.readouterr().out
    assert "**met**: no crash; **MISSED**: moved at most 0.3 m; **MISSED**: bucket within 0.5 m" in printed and "1 flight(s): the mark met in 0, missed in 1" in printed
    assert json.loads((tmp_path / "out.json").read_text())["flights"][0]["bucket_from_return_m"] == 9.97


def test_with_no_gps_fault_anything_followed_misses_the_mark_and_nothing_followed_meets_it(tmp_path):
    run, folder = flight_folder(tmp_path / "quiet", step_north=0.0, guard_says=(), fault=False)
    item = step_guard_flights.flight(run, folder)
    assert item["steps"] == [] and item["mark"] == {"flew": True, "moved": None, "bucket": True, "quiet": True} and item["gps_faults"] == 0
    assert "| none |" in step_guard_flights.render([item])
    run, folder = flight_folder(tmp_path / "noisy", step_north=0.0, guard_says=((0.6, 0.0),), fault=False)
    item = step_guard_flights.flight(run, folder)
    assert item["mark"]["quiet"] is False and "the mission followed 1" in item["problems"][0]


def test_a_frame_the_guard_gave_up_on_is_said(tmp_path):
    run, folder = flight_folder(tmp_path, guard_says=())
    with (run / "launch.log").open("a") as log:
        log.write(said(61.0, "position step: the local position can no longer be followed (no velocity while a position step was being followed): it is no position from here on").replace("[WARN]", "[ERROR]"))
    item = step_guard_flights.flight(run, folder)
    assert item["gave_up"] == "no velocity while a position step was being followed"
    assert "the guard gave up: no velocity" in step_guard_flights.render([item])


def test_a_crash_ardupilot_names_is_in_the_row_and_misses_the_mark_whatever_the_runs_status(tmp_path):
    run, folder = flight_folder(tmp_path)
    log = folder / f"{run.name}.BIN"
    log.write_bytes(log.read_bytes() + flight_test.message_at(64.9 + AHEAD_S, "Crash: Disarming: AngErr=62>30, Accel=0.1<3.0"))
    result = json.loads((run / "result.json").read_text())
    (run / "result.json").write_text(json.dumps({**result, "status": "INVALID", "reason": "the IMU rate was not held"}))
    item = step_guard_flights.flight(run, folder)
    assert item["crashes"] == ["66.9 s: Crash: Disarming: AngErr=62>30, Accel=0.1<3.0"] and item["mark"]["flew"] is False
    table = step_guard_flights.render([item])
    assert "INVALID: the IMU rate was not held" in table and "**MISSED**: no crash" in table and "**ArduPilot: 66.9 s: Crash: Disarming" in table
