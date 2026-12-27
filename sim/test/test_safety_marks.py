"""The marks three flight-safety fixes are held to in a sim flight (sim/safety_marks.py), on made-up records. pymavlink is a stand-in."""

import json
import sys
import types
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import safety_marks as marks  # noqa: E402
from safety_marks import MODE, REQUEST, UPLOAD_ANSWER, MarksError  # noqa: E402


def pose(t, name, e, n, u):
    return {"t": t, "pose": name, "e": e, "n": n, "u": u}


def event(t, name, **more):
    return {"t": t, "event": name, **more}


def survey_trace(height_after_loss, rtl_at=90.0):
    """A survey at 10.9 m that climbs to 14.2 m from t=42, flies on at `height_after_loss(t)` from the loss at t=52, and returns from `rtl_at`."""
    trace = [event(10.0, "armed", mode="GUIDED")]
    for step in range(0, 1000):
        t = 30.0 + 0.1 * step
        if t < 42.0:
            u = 10.9
        elif t < 52.0:
            u = min(14.2, 10.9 + (t - 42.0))
        elif t < rtl_at:
            u = height_after_loss(t)
        else:
            u = max(0.2, 15.0 - (t - rtl_at))  # the return and the landing: not the survey's height any more
        trace.append(pose(round(t, 3), "vehicle", 50.0, 18.0, u))
    trace.append(event(rtl_at, "mode", mode="RTL"))
    return trace


FAULTS = [
    {"t": 40.0, "since_arm_s": 30.0, "event": "rangefinder", "what": "on", "scale": 0.75},
    {"t": 52.0, "since_arm_s": 42.0, "event": "rangefinder", "what": "on", "scale": 2.0},
    {"t": 77.0, "since_arm_s": 67.0, "event": "rangefinder", "what": "off", "at_s": 67.0},
]


def test_a_fault_ends_at_the_next_change_to_the_rangefinder_and_one_never_undone_has_no_end():
    assert marks.range_faults(FAULTS) == [(40.0, 52.0, 0.75), (52.0, 77.0, 2.0)]
    assert marks.range_faults(FAULTS[:1] + [{"t": 45.0, "event": "glitch", "what": "on"}]) == [(40.0, None, 0.75)]
    assert marks.range_faults([{"t": 45.0, "event": "mode", "what": "on", "mode": "RTL"}]) == []


def test_a_survey_that_keeps_its_height_after_the_loss_meets_the_mark_and_the_return_is_not_counted():
    found = marks.survey_marks(survey_trace(lambda t: 14.2 - 0.1 * (t > 60.0)), FAULTS)
    assert found["passed"] and found["fell_m"] == pytest.approx(0.1) and found["height_at_loss_m"] == pytest.approx(14.2)
    assert (found["lost_at_s"], found["lost_for_s"], found["scale"]) == (52.0, 25.0, 2.0)
    assert found["judged_until"] == "the mode left GUIDED" and found["judged_until_s"] == 90.0 and found["lowest_m"] == pytest.approx(14.1)


def test_a_survey_that_comes_down_on_the_barometer_three_seconds_after_the_loss_does_not():
    found = marks.survey_marks(survey_trace(lambda t: 14.2 if t < 55.0 else max(11.2, 14.2 - (t - 55.0))), FAULTS)
    assert not found["passed"] and found["fell_m"] == pytest.approx(3.0) and found["lowest_m"] == pytest.approx(11.2)
    assert found["lowest_after_s"] == pytest.approx(6.0, abs=0.11)


def test_a_flight_with_no_rangefinder_fault_has_no_survey_mark():
    with pytest.raises(MarksError, match="no rangefinder fault"):
        marks.survey_marks(survey_trace(lambda t: 14.2), [])


def recovery_trace(landed_east=2.0, bucket_end=(0.0, 0.0), came_down_to=0.8):
    """The bucket let go at t=100 under a vehicle at 0.8 m, which is up and to the side by t=112 and down and disarmed at t=130."""
    trace = [event(10.0, "armed", mode="GUIDED")]
    for step in range(0, 400):
        t = 90.0 + 0.1 * step
        if t < 100.0:
            e, u = 0.0, 0.8
        elif t < 106.0:
            e, u = 0.0, min(3.7, max(came_down_to, 0.8 + (t - 101.0)))
        elif t < 112.0:
            e, u = min(landed_east, (t - 106.0) * landed_east / 4.0), 3.7
        else:
            e, u = landed_east, max(0.195, 3.7 - 0.5 * (t - 112.0))
        trace.append(pose(round(t, 3), "vehicle", e, 0.0, u))
        at = (0.0, 0.0) if t < 104.0 else bucket_end
        trace.append(pose(round(t, 3), "bucket", at[0], at[1], 0.02))
    trace.append(event(125.0, "disarmed", mode="LAND"))
    return trace


BRIDGE = [{"t": 60.0, "event": "bucket_grabbed", "name": "bucket"}, {"t": 100.0, "event": "bucket_released", "name": "bucket", "at": [0.0, 0.0, 0.0]}]


def test_a_landing_two_metres_from_the_bucket_meets_the_mark():
    found = marks.recovery_marks(recovery_trace(), BRIDGE)
    assert found["passed"] and found["landed_from_bucket_m"] == pytest.approx(2.0) and found["bucket_moved_m"] == 0.0
    assert found["released_at_s"] == 100.0 and found["vehicle_height_at_release_m"] == pytest.approx(0.8)
    assert found["lowest_within_1m_of_bucket_m"] == pytest.approx(0.8) and found["left_the_bucket_after_s"] == pytest.approx(8.0, abs=0.11)
    assert "rangefinder_lost" not in found


def test_a_landing_on_the_bucket_or_a_bucket_that_was_moved_does_not():
    on_it = marks.recovery_marks(recovery_trace(landed_east=0.0), BRIDGE)
    assert not on_it["passed"] and on_it["landed_from_bucket_m"] == 0.0 and on_it["lowest_within_1m_of_bucket_m"] == pytest.approx(0.195)
    knocked = marks.recovery_marks(recovery_trace(bucket_end=(0.3, 0.0)), BRIDGE)
    assert not knocked["passed"] and knocked["bucket_moved_m"] == pytest.approx(0.3) and knocked["landed_from_bucket_m"] == pytest.approx(1.7)
    never_down = [line for line in recovery_trace() if line.get("event") != "disarmed"]
    assert not marks.recovery_marks(never_down, BRIDGE)["passed"]


def test_a_recovery_that_never_let_go_has_no_mark():
    with pytest.raises(MarksError, match="never let the bucket go"):
        marks.recovery_marks(recovery_trace(), BRIDGE[:1])


def test_the_hold_while_the_rangefinder_is_lost_is_measured():
    lost = [{"t": 102.0, "event": "rangefinder", "what": "on", "scale": 0.02}, {"t": 105.0, "event": "rangefinder", "what": "off"}]
    hold = marks.recovery_marks(recovery_trace(), BRIDGE, lost)["rangefinder_lost"][0]
    assert (hold["lost_after_release_s"], hold["lost_for_s"], hold["scale"]) == (2.0, 3.0, 0.02)
    assert hold["height_at_loss_m"] == pytest.approx(1.8) and hold["highest_m"] == pytest.approx(3.7) and hold["lowest_m"] == pytest.approx(1.8)
    assert hold["furthest_from_where_it_was_m"] == 0.0 and hold["from_bucket_at_loss_m"] == 0.0


def test_auto_asked_for_from_guided_meets_the_mark_and_the_upload_answer_carries_the_mode():
    found = marks.mode_marks(
        [
            (0.0, 1, 1, MODE, "STABILIZE"),
            (0.5, 1, 191, REQUEST, "GUIDED"),
            (1.0, 1, 1, MODE, "GUIDED"),
            (13.0, 1, 1, MODE, "GUIDED"),
            (13.1, 1, 1, UPLOAD_ANSWER, 0),
            (13.2, 1, 191, REQUEST, "AUTO"),
            (13.3, 1, 1, MODE, "AUTO"),
        ]
    )
    assert found["passed"] and found["auto_requests"] == 1 and found["auto_out_of_guided"] == 0
    assert found["uploads"] == [{"wall": 13.1, "result": 0, "mode": "GUIDED", "asked_since_that_heartbeat": []}]
    assert found["requests"][1] == {"wall": 13.2, "from": [1, 191], "asked": "AUTO", "mode_before": "GUIDED", "asked_since_that_heartbeat": [], "mode_after": "AUTO"}


def test_auto_asked_for_in_loiter_or_just_after_the_pilots_switch_does_not():
    in_loiter = marks.mode_marks([(12.0, 1, 1, MODE, "GUIDED"), (12.7, 246, 193, REQUEST, "LOITER"), (12.8, 1, 1, MODE, "LOITER"), (13.2, 1, 191, REQUEST, "AUTO"), (13.3, 1, 1, MODE, "AUTO")])
    assert not in_loiter["passed"] and in_loiter["auto_out_of_guided"] == 1 and in_loiter["requests"][1]["mode_before"] == "LOITER"
    # The heartbeat still says GUIDED, but the pilot's LOITER was asked for after it: the mode is not known to be GUIDED.
    stale = marks.mode_marks([(12.0, 1, 1, MODE, "GUIDED"), (12.7, 246, 193, REQUEST, "LOITER"), (12.75, 1, 191, REQUEST, "AUTO"), (13.0, 1, 1, MODE, "AUTO")])
    assert not stale["passed"] and stale["requests"][1]["asked_since_that_heartbeat"] == ["LOITER"] and stale["requests"][1]["mode_before"] == "GUIDED"
    paused = marks.mode_marks([(12.0, 1, 1, MODE, "GUIDED"), (12.7, 246, 193, REQUEST, "LOITER"), (12.8, 1, 1, MODE, "LOITER"), (13.1, 1, 1, UPLOAD_ANSWER, 0), (40.0, 246, 193, REQUEST, "LAND")])
    assert paused["passed"] and paused["auto_requests"] == 0 and paused["uploads"][0]["mode"] == "LOITER" and paused["requests"][1]["mode_after"] is None


CLOCK = [event(30.0, "clock", wall=1000.0), event(35.0, "clock", wall=1005.0), event(40.0, "clock", wall=1015.0), event(32.0, "armed", mode="GUIDED"), event(38.0, "disarmed", mode="RTL")]


def test_the_logs_wall_times_become_seconds_since_arming_and_what_is_outside_the_flight_is_left_out():
    assert marks.sim_time_at(CLOCK, 1002.5) == 32.5 and marks.sim_time_at(CLOCK, 1010.0) == 37.5 and marks.sim_time_at(CLOCK, 999.0) is None
    messages = [(1001.0, 1, 1, MODE, "STABILIZE"), (1002.5, 1, 1, MODE, "GUIDED"), (1010.0, 1, 191, REQUEST, "AUTO"), (1014.0, 1, 191, REQUEST, "RTL"), (2000.0, 1, 1, MODE, "RTL")]
    assert marks.in_the_flight(messages, CLOCK) == [(0.5, 1, 1, MODE, "GUIDED"), (5.5, 1, 191, REQUEST, "AUTO")]
    with pytest.raises(MarksError, match="never armed"):
        marks.in_the_flight(messages, CLOCK[:3])


class Message:
    def __init__(self, kind, system, component, stamp, **fields):
        self._kind, self._system, self._component, self._timestamp = kind, system, component, stamp
        self.__dict__.update(fields)

    def get_type(self):
        return self._kind

    def get_srcSystem(self):
        return self._system

    def get_srcComponent(self):
        return self._component


LOG = [
    Message("HEARTBEAT", 1, 1, 1002.5, autopilot=3, custom_mode=4),
    Message("HEARTBEAT", 1, 191, 1002.6, autopilot=8, custom_mode=0),  # MAVROS's own heartbeat is nobody's mode
    Message("HEARTBEAT", 255, 230, 1002.7, autopilot=8, custom_mode=0),
    Message("MISSION_ACK", 245, 191, 1002.8, type=0, mission_type=0),  # an answer from a tool, not the flight controller's
    Message("MISSION_ACK", 1, 1, 1003.0, type=0, mission_type=1),  # the fence's upload, not a mission's
    Message("MISSION_ACK", 1, 1, 1004.0, type=0, mission_type=0),
    Message("SET_MODE", 1, 191, 1004.5, custom_mode=3),
    Message("COMMAND_LONG", 246, 193, 1006.0, command=176, param2=5.0),
    Message("COMMAND_LONG", 246, 193, 1006.5, command=511, param2=24.0),
    Message("HEARTBEAT", 1, 1, 1007.0, autopilot=3, custom_mode=27),
]


def with_log(monkeypatch, messages):
    queue = list(messages)
    log = types.SimpleNamespace(recv_match=lambda: queue.pop(0) if queue else None)
    monkeypatch.setitem(sys.modules, "pymavlink", types.SimpleNamespace(mavutil=types.SimpleNamespace(mavlink_connection=lambda path: log)))


def test_the_log_is_read_as_modes_requests_and_upload_answers(monkeypatch):
    with_log(monkeypatch, LOG)
    assert list(marks.read_tlog(Path("flight.tlog"))) == [
        (1002.5, 1, 1, MODE, "GUIDED"),
        (1004.0, 1, 1, UPLOAD_ANSWER, 0),
        (1004.5, 1, 191, REQUEST, "AUTO"),
        (1006.0, 246, 193, REQUEST, "LOITER"),
        (1007.0, 1, 1, MODE, "27"),
    ]


def write_run(folder, trace, **files):
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "trace.jsonl").write_text("".join(json.dumps(line) + "\n" for line in trace))
    for name, lines in files.items():
        (folder / f"{name}.jsonl").write_text("".join(json.dumps(line) + "\n" for line in lines))
    return folder


def test_the_tool_prints_and_keeps_the_marks_and_its_exit_code_says_whether_they_were_met(tmp_path, monkeypatch, capsys):
    good = write_run(tmp_path / "good", survey_trace(lambda t: 14.2), gps_events=FAULTS)
    assert marks.main(["survey", str(good)]) == 0
    assert json.loads(capsys.readouterr().out) == json.loads((good / "safety_marks_survey.json").read_text())
    bad = write_run(tmp_path / "bad", survey_trace(lambda t: 14.2 if t < 55.0 else 11.2), gps_events=FAULTS)
    assert marks.main(["survey", str(bad)]) == 1 and json.loads(capsys.readouterr().out)["fell_m"] == pytest.approx(3.0)
    recovery = write_run(tmp_path / "recovery", recovery_trace(), payload_bridge=BRIDGE)
    assert marks.main(["recovery", str(recovery)]) == 0 and json.loads(capsys.readouterr().out)["landed_from_bucket_m"] == pytest.approx(2.0)
    assert marks.main(["recovery", str(good)]) == 2 and "payload_bridge.jsonl is not there" in capsys.readouterr().err
    assert marks.main(["survey", str(recovery)]) == 2 and "no rangefinder fault" in capsys.readouterr().err
    assert marks.main(["survey"]) == 2 and marks.main(["mode", str(good)]) == 2 and marks.main(["landing", str(good)]) == 2
    capsys.readouterr()
    with_log(monkeypatch, LOG)
    flight = write_run(tmp_path / "flight", CLOCK)
    assert marks.main(["mode", str(flight), "flight.tlog"]) == 0
    found = json.loads(capsys.readouterr().out)
    assert found["auto_requests"] == 1 and found["requests"][0] == {"from": [1, 191], "asked": "AUTO", "mode_before": "GUIDED", "asked_since_that_heartbeat": [], "mode_after": "27", "since_arm_s": 2.5}
    assert [(item["asked"], item["since_arm_s"]) for item in found["requests"]] == [("AUTO", 2.5), ("LOITER", 3.5)]
    assert found["uploads"] == [{"result": 0, "mode": "GUIDED", "asked_since_that_heartbeat": [], "since_arm_s": 2.0}]
