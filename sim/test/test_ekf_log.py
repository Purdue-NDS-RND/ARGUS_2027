"""EKF3 against the simulator, from a dataflash log (sim/ekf_log.py), on logs built here byte by byte."""

import json
import os
import struct
import sys
from pathlib import Path

import pytest

SIM = Path(__file__).resolve().parents[1]
REPO = SIM.parent
sys.path[:0] = [str(SIM), str(REPO / "tools"), str(REPO / "tools" / "test")]

import ekf_log  # noqa: E402
import test_dataflash_params as logs  # noqa: E402

HEAD = b"\xa3\x95"
XKF1_FMT = logs.fmt(30, "XKF1", "QBccCfffffffccce", "TimeUS,C,Roll,Pitch,Yaw,VN,VE,VD,dPD,PN,PE,PD,GX,GY,GZ,OH")
SIM2_FMT = logs.fmt(31, "SIM2", "QffffffffB", "TimeUS,PN,PE,PD,VN,VE,VD,As,ASpdU,UFC")
POS_FMT = logs.fmt(32, "POS", "QLLfff", "TimeUS,Lat,Lng,Alt,RelHomeAlt,RelOriginAlt")
SIM_FMT = logs.fmt(33, "SIM", "QccCfLLffff", "TimeUS,Roll,Pitch,Yaw,Alt,Lat,Lng,Q1,Q2,Q3,Q4")
XKFS_FMT = logs.fmt(34, "XKFS", "QBBBBBBBBB", "TimeUS,C,MI,BI,GI,AI,SS,GPS_GTA,GPS_CHK_WAIT,MAG_FUSION")
OF_FMT = logs.fmt(35, "OF", "QBffff", "TimeUS,Qual,flowX,flowY,bodyX,bodyY")
FORMATS = [logs.FMT_FMT, logs.PARM_FMT, logs.MSG_FMT, XKF1_FMT, SIM2_FMT, POS_FMT, SIM_FMT, XKFS_FMT, OF_FMT]
HOME = (341750000, -1184825000)
METRES_PER_E7 = 0.0111319


def xkf1(t, north, east, down, core=0):
    return HEAD + bytes([30]) + struct.pack("<QBhhHfffffffhhhi", int(t * 1e6), core, 0, 0, 0, 0.0, 0.0, 0.0, 0.0, north, east, down, 0, 0, 0, 0)


def sim2(t, north, east, down, vn=0.0, ve=0.0):
    return HEAD + bytes([31]) + struct.pack("<QffffffffB", int(t * 1e6), north, east, down, vn, ve, 0.0, 0.0, 0.0, 0)


def _latlon(north, east):
    return HOME[0] + int(round(north / METRES_PER_E7)), HOME[1] + int(round(east / (METRES_PER_E7 * 0.82744)))  # cos(34.175 degrees)


def pos(t, north, east):
    return HEAD + bytes([32]) + struct.pack("<Qiifff", int(t * 1e6), *_latlon(north, east), 0.0, 0.0, 0.0)


def sim(t, north, east):
    return HEAD + bytes([33]) + struct.pack("<QhhHfiiffff", int(t * 1e6), 0, 0, 0, 0.0, *_latlon(north, east), 1.0, 0.0, 0.0, 0.0)


def xkfs(t, source_set, core=0):
    """EKF3's sensor selection; `source_set` is as logged, 0 for source set 1."""
    return HEAD + bytes([34]) + struct.pack("<QBBBBBBBBB", int(t * 1e6), core, 0, 0, 0, 0, source_set, 1, 0, 1)


def flow_sample(t):
    return HEAD + bytes([35]) + struct.pack("<QBffff", int(t * 1e6), 200, 0.1, 0.0, 0.1, 0.0)


def parm_at(t, name, value):
    return HEAD + bytes([64]) + struct.pack("<Q16sff", int(t * 1e6), name.encode(), value, 0.0)


def write_log(path, events, ekf_type=10.0):
    head = FORMATS + [logs.msg("ArduCopter V4.6.3 (92b0cd78)"), logs.parm("AHRS_EKF_TYPE", ekf_type), logs.parm("SIM_GPS_GLITCH_X", 0.0), logs.parm("SIM_GPS_GLITCH_Y", 0.0)]
    path.write_bytes(b"".join(head + sorted(events, key=lambda part: struct.unpack_from("<Q", part, 3)[0])))
    return path


def flight(ekf_error=(0.3, -0.4), moving_error=(0.6, 0.8)):
    """On the ground to 10 s, a hover at 10 m to 40 s, north at 2 m/s to 60 s. EKF3 is off by `ekf_error` standing and hovering, by `moving_error` moving."""
    events = []
    for step in range(0, 600):
        t = step * 0.1
        if t < 10.0:
            north, down, vn, error = 0.0, -0.195, 0.0, ekf_error
        elif t < 40.0:
            north, down, vn, error = 0.0, -10.0, 0.0, ekf_error
        else:
            north, down, vn, error = (t - 40.0) * 2.0, -10.0, 2.0, moving_error
        events += [sim2(t, north, 0.0, down, vn=vn), xkf1(t, north + error[0], error[1], down + 0.2), xkf1(t, north + 9.0, 9.0, down, core=1)]
    return events


def test_offsets_are_split_into_ground_hover_and_moving(tmp_path):
    found = ekf_log.offsets(ekf_log.read_log(write_log(tmp_path / "a.BIN", flight())))
    assert found["hover"]["samples"] == 300 and found["moving"]["samples"] == 200 and found["ground"]["samples"] == 100
    assert abs(found["hover"]["horizontal_median_m"] - 0.5) < 1e-3 and abs(found["hover"]["north_mean_m"] - 0.3) < 1e-3 and abs(found["hover"]["east_mean_m"] + 0.4) < 1e-3
    assert abs(found["moving"]["horizontal_median_m"] - 1.0) < 1e-3 and abs(found["moving"]["horizontal_max_m"] - 1.0) < 1e-3
    assert abs(found["hover"]["down_mean_m"] - 0.2) < 1e-3
    assert found["core"] == 0  # the second core's 9 m is not the first core's offset


def test_a_log_without_the_simulators_position_has_no_offsets(tmp_path):
    events = [xkf1(step * 0.1, 0.0, 0.0, -10.0) for step in range(50)]
    found = ekf_log.offsets(ekf_log.read_log(write_log(tmp_path / "a.BIN", events)))
    assert found["hover"] is None and found["moving"] is None and "SIM2" in found["problem"]


def test_samples_during_a_gps_fault_and_just_after_are_left_out_of_the_offsets(tmp_path):
    events = flight()
    events += [parm_at(20.05, "SIM_GPS_GLITCH_X", 4.5e-5), parm_at(25.05, "SIM_GPS_GLITCH_X", 0.0)]
    log = ekf_log.read_log(write_log(tmp_path / "a.BIN", events))
    assert ekf_log.fault_windows(log) == [pytest.approx((20.05, 25.05))]
    found = ekf_log.offsets(log)
    left_out = int(round((5.0 + ekf_log.SETTLE_S) * 10))
    assert found["hover"]["samples"] + found["moving"]["samples"] == 500 - left_out and found["left_out_for_gps_faults"] == left_out


def test_a_fault_still_set_at_the_end_runs_to_the_end_of_the_log(tmp_path):
    events = flight() + [parm_at(50.0, "SIM_GPS_GLITCH_Y", 4.5e-5)]
    log = ekf_log.read_log(write_log(tmp_path / "a.BIN", events))
    assert ekf_log.fault_windows(log) == [(50.0, log.last_s)]


def glitch_flight(estimate):
    """A hover; GPS glitched from 20 s to 30 s. `estimate(t)` is how far north of the truth the position estimate is."""
    events = [parm_at(20.0, "SIM_GPS_GLITCH_X", 4.5e-5), parm_at(30.0, "SIM_GPS_GLITCH_X", 0.0)]
    for step in range(0, 500):
        t = step * 0.1
        events += [sim(t, 0.0, 0.0), pos(t, estimate(t), 0.0)]
    return events


def test_an_estimate_that_steps_with_the_glitch_jumped(tmp_path):
    log = ekf_log.read_log(write_log(tmp_path / "a.BIN", glitch_flight(lambda t: 5.0 if 22.0 <= t < 31.0 else 0.0), ekf_type=3.0))
    (found,) = ekf_log.glitches(log)
    assert found["verdict"] == "jumped" and abs(found["moved_m"] - 5.0) < 0.05 and abs(found["largest_step_m"] - 5.0) < 0.05
    assert abs(found["jump_after_s"] - 2.0) < 0.15 and abs(found["off_for_s"] - 9.0) < 0.15
    assert abs(found["moved_after_m"] - 5.0) < 0.05  # still off when the glitch ended, back within the settling time


def test_an_estimate_that_stays_on_the_truth_held(tmp_path):
    log = ekf_log.read_log(write_log(tmp_path / "a.BIN", glitch_flight(lambda t: 0.02)))
    (found,) = ekf_log.glitches(log)
    assert found["verdict"] == "held" and found["moved_m"] < 0.05 and found["jump_after_s"] is None


def test_an_estimate_pulled_slowly_is_not_called_a_jump(tmp_path):
    log = ekf_log.read_log(write_log(tmp_path / "a.BIN", glitch_flight(lambda t: min(max(t - 20.0, 0.0), 10.0) * 0.3 - max(t - 30.0, 0.0) * 0.3), ekf_type=3.0))
    (found,) = ekf_log.glitches(log)
    assert found["verdict"] == "moved slowly" and abs(found["moved_m"] - 3.0) < 0.1 and found["largest_step_m"] < ekf_log.JUMP_M


def test_a_jump_just_as_the_glitch_ends_is_still_a_jump(tmp_path):
    """EKF3 gives up on a rejected fix after 10 s: for a 10 s glitch the vehicle's position steps as the glitch ends, and briefly."""
    log = ekf_log.read_log(write_log(tmp_path / "a.BIN", glitch_flight(lambda t: 5.0 if 30.05 <= t < 30.25 else 0.0), ekf_type=3.0))
    (found,) = ekf_log.glitches(log)
    assert found["verdict"] == "jumped" and found["moved_m"] < 0.05 and abs(found["moved_after_m"] - 5.0) < 0.05
    assert abs(found["jump_after_s"] - 10.1) < 0.15 and abs(found["off_for_s"] - 0.2) < 0.05 and found["end_m"] < 0.05


def test_ekf3s_own_position_through_a_fault_is_reported_beside_the_estimate(tmp_path):
    """On the sim's estimator the vehicle's position holds while EKF3, running beside it, follows the glitch."""
    events = glitch_flight(lambda t: 0.0)
    for step in range(0, 500):
        t = step * 0.1
        events += [sim2(t, 0.0, 0.0, -10.0), xkf1(t, 4.0 if 23.0 <= t < 31.0 else 0.0, 0.0, -10.0)]
    (found,) = ekf_log.glitches(ekf_log.read_log(write_log(tmp_path / "a.BIN", events)))
    assert found["verdict"] == "held"
    assert found["ekf3"]["verdict"] == "jumped" and abs(found["ekf3"]["moved_m"] - 4.0) < 1e-3 and abs(found["ekf3"]["jump_after_s"] - 3.0) < 0.15


def test_no_fault_no_glitches(tmp_path):
    assert ekf_log.glitches(ekf_log.read_log(write_log(tmp_path / "a.BIN", flight()))) == []


# --- EKF3's sources: the flow sensor, the source set, and whether any flow arrived ----


def selection(sets):
    """A flight in which both cores log the source set every 0.5 s: `sets(t)` is the set as logged."""
    return [xkfs(step * 0.5, sets(step * 0.5), core) for step in range(0, 120) for core in (0, 1)]


def test_the_sources_of_a_flight_that_stayed_on_set_1_with_a_flow_sensor_named_and_nothing_from_it(tmp_path):
    log = ekf_log.read_log(write_log(tmp_path / "a.BIN", flight() + selection(lambda t: 0) + [parm_at(0.0, "FLOW_TYPE", 5.0)], ekf_type=3.0))
    found = ekf_log.sources(log)
    assert found == {"flow_type": 5, "source_sets": [1], "source_set_samples": 240, "source_set_changes": [], "flow_samples": 0, "problem": ""}


def test_a_flight_sent_to_source_set_2_says_when(tmp_path):
    log = ekf_log.read_log(write_log(tmp_path / "a.BIN", flight() + selection(lambda t: 1 if 20.0 <= t < 30.0 else 0), ekf_type=3.0))
    found = ekf_log.sources(log)
    assert found["flow_type"] is None and found["source_sets"] == [1, 2]
    assert found["source_set_changes"] == [{"t": 20.0, "to": 2}, {"t": 30.0, "to": 1}]
    assert "source set 2" in found["problem"] and "20.0 s" in found["problem"]


def test_flow_that_reached_the_flight_controller_is_counted(tmp_path):
    log = ekf_log.read_log(write_log(tmp_path / "a.BIN", flight() + selection(lambda t: 0) + [flow_sample(12.0), flow_sample(12.1)], ekf_type=3.0))
    found = ekf_log.sources(log)
    assert found["flow_samples"] == 2 and "2 optical flow samples" in found["problem"]


def test_a_log_with_no_sensor_selection_cannot_say_which_set_was_flown(tmp_path):
    found = ekf_log.sources(ekf_log.read_log(write_log(tmp_path / "a.BIN", flight(), ekf_type=3.0)))
    assert found["source_sets"] == [] and found["source_set_samples"] == 0 and "no XKFS" in found["problem"]


def test_the_command_line_names_each_logs_sources(tmp_path, capsys):
    path = write_log(tmp_path / "a.BIN", flight() + selection(lambda t: 0) + [parm_at(0.0, "FLOW_TYPE", 5.0)], ekf_type=3.0)
    assert ekf_log.main(["sources", str(path)]) == 0
    assert "a.BIN  AHRS_EKF_TYPE 3  FLOW_TYPE 5  source set 1 in all 240 XKFS samples  0 optical flow samples (OF)" in capsys.readouterr().out
    other = write_log(tmp_path / "b.BIN", flight() + selection(lambda t: 1 if t >= 20.0 else 0), ekf_type=3.0)
    assert ekf_log.main(["sources", str(path), str(other)]) == 1  # one of them left set 1
    assert "b.BIN" in capsys.readouterr().out


# --- the readback after a flight -------------------------------------------------


def run_folder(tmp_path, estimator):
    run_dir = tmp_path / "run"
    run_dir.mkdir(parents=True)
    manifest = {"name": "x", "mission": "hover"}
    if estimator is not None:
        manifest["estimator"] = estimator
    (run_dir / "scenario.json").write_text(json.dumps(manifest))
    return run_dir


def test_the_readback_takes_the_estimator_from_the_flights_own_log(tmp_path):
    logs_dir = tmp_path / "logs"
    logs_dir.mkdir()
    old = write_log(logs_dir / "00000007.BIN", flight(), ekf_type=10.0)
    os.utime(old, (1000.0, 1000.0))
    new = write_log(logs_dir / "00000008.BIN", flight(), ekf_type=3.0)
    os.utime(new, (2000.0, 2000.0))
    run_dir = run_folder(tmp_path, "ekf3")
    report = ekf_log.readback(run_dir, logs_dir, since_s=1500.0)
    assert report["asked"] == "ekf3" and report["logs"] == ["00000008.BIN"] and report["ahrs_ekf_type"] == [3] and report["matches"] is True and report["problem"] == ""
    assert json.loads((run_dir / ekf_log.READBACK_FILE).read_text()) == report
    assert ekf_log.read_readback(run_dir) == report
    assert abs(report["offsets"][0]["hover"]["horizontal_median_m"] - 0.5) < 1e-3
    assert report["sources"] == [ekf_log.sources(ekf_log.read_log(new))] and report["sources"][0]["flow_type"] is None


def test_the_readback_says_when_the_flight_was_on_another_estimator(tmp_path):
    logs_dir = tmp_path / "logs"
    logs_dir.mkdir()
    write_log(logs_dir / "00000008.BIN", flight(), ekf_type=10.0)
    report = ekf_log.readback(run_folder(tmp_path, "ekf3"), logs_dir, since_s=0.0)
    assert report["matches"] is False and "AHRS_EKF_TYPE 10" in report["problem"] and "3" in report["problem"]


def test_a_run_folder_from_before_the_option_was_flown_on_the_sims_estimator(tmp_path):
    logs_dir = tmp_path / "logs"
    logs_dir.mkdir()
    write_log(logs_dir / "00000008.BIN", flight(), ekf_type=10.0)
    report = ekf_log.readback(run_folder(tmp_path, None), logs_dir, since_s=0.0)
    assert report["asked"] == "sim" and report["matches"] is True


def test_the_readback_says_when_the_flight_left_no_log(tmp_path):
    logs_dir = tmp_path / "logs"
    logs_dir.mkdir()
    old = write_log(logs_dir / "00000007.BIN", flight(), ekf_type=3.0)
    os.utime(old, (1000.0, 1000.0))
    report = ekf_log.readback(run_folder(tmp_path, "ekf3"), logs_dir, since_s=1500.0)
    assert report["logs"] == [] and report["matches"] is None and "no flight log" in report["problem"]
    assert ekf_log.readback(run_folder(tmp_path / "other", "ekf3"), tmp_path / "missing", since_s=0.0)["matches"] is None


def test_an_estimator_changed_in_flight_does_not_match(tmp_path):
    logs_dir = tmp_path / "logs"
    logs_dir.mkdir()
    write_log(logs_dir / "00000008.BIN", flight() + [parm_at(30.0, "AHRS_EKF_TYPE", 10.0)], ekf_type=3.0)
    report = ekf_log.readback(run_folder(tmp_path, "ekf3"), logs_dir, since_s=0.0)
    assert report["matches"] is False and "changed" in report["problem"]


def test_the_command_line_reads_offsets_and_the_readback(tmp_path, capsys):
    path = write_log(tmp_path / "a.BIN", flight(), ekf_type=3.0)
    out = tmp_path / "offsets.json"
    assert ekf_log.main(["offsets", str(path), "--json", str(out)]) == 0
    printed = capsys.readouterr().out
    assert "a.BIN" in printed and "0.50" in printed and "1.00" in printed
    assert json.loads(out.read_text())["logs"][0]["ahrs_ekf_type"] == 3
    run_dir = run_folder(tmp_path, "ekf3")
    assert ekf_log.main(["readback", str(run_dir), "--logs", str(tmp_path), "--since", "0"]) == 0
    assert "AHRS_EKF_TYPE 3" in capsys.readouterr().out
    assert ekf_log.main(["readback", str(run_folder(tmp_path / "b", "sim")), "--logs", str(tmp_path), "--since", "0"]) == 1  # asked sim, the log says 3
