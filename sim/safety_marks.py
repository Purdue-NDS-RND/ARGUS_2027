#!/usr/bin/env python3
"""The numbers three flight-safety fixes are held to in a sim flight, read from the simulator's own records.

  python3 sim/safety_marks.py survey <run folder>
  python3 sim/safety_marks.py recovery <run folder>
  python3 sim/safety_marks.py mode <run folder> <mavlink.tlog>

`survey`: how far the vehicle's true height fell under the height it had when the rangefinder's reading was
lost (the last rangefinder fault in the run's gps_events.jsonl), up to the first flight mode after it that is
not GUIDED (the survey is over then) or the flight's end. The mark is 0.3 m.

`recovery`: where the vehicle landed from the bucket (the mark is 1.5 m, on the ground), how far the bucket
is from where it stood two seconds after the gripper let it go (payload_bridge.jsonl's `bucket_released`),
the lowest the vehicle came within a metre of the bucket after that, and, when the run has a rangefinder
fault, how far the vehicle moved while it lasted.

`mode`: every request for a flight mode in the flight's MAVLink log (a SET_MODE message or a DO_SET_MODE
command, whoever sent it), with the mode the flight controller's heartbeat gave before and after it, and every
answer to a mission upload with the mode at that moment. The mark: no request for AUTO while the mode is
anything but GUIDED. A request made after another mode was asked for and before the next heartbeat counts as
made out of GUIDED: the heartbeat is then older than the mode. The log is MAVProxy's, kept only until the
next flight (sim/.state/logs/latest/mavlink.tlog), and reading it needs pymavlink, which the sim's image has:

  docker run --rm -v "$PWD:$PWD" -w "$PWD" argus-sim:humble python3 sim/safety_marks.py mode <run folder> sim/.state/logs/latest/mavlink.tlog

Each prints its numbers as JSON and writes them to <run folder>/safety_marks_<name>.json. Exit code 0 when the
mark is met, 1 when it is not, 2 when the records cannot be read. Poses and events are the runner's
trace.jsonl: true positions from Gazebo, on sim time. The standard library only, but for the log's reader.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Iterable, List, Optional, Tuple

HEIGHT_MARK_M = 0.3  # a survey may not fall further than this under its height at the loss
LANDING_MARK_M = 1.5  # a recovery's landing is at least this far from the bucket
BUCKET_SETTLE_S = 2.0  # after the release the bucket is taken to stand where it will
BUCKET_MOVED_M = 0.1  # further than this from there, and it was moved
NEAR_BUCKET_M = 1.0  # "over the bucket": within this of it, horizontally
COPTER_MODES = {0: "STABILIZE", 1: "ACRO", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 6: "RTL", 7: "CIRCLE", 9: "LAND", 16: "POSHOLD", 17: "BRAKE", 21: "SMART_RTL"}
DO_SET_MODE = 176  # MAV_CMD_DO_SET_MODE
AUTOPILOT, AUTOPILOT_COMPONENT = 3, 1  # MAV_AUTOPILOT_ARDUPILOTMEGA, and the component its heartbeat comes from
MODE, REQUEST, UPLOAD_ANSWER = "mode", "request", "upload_answer"


class MarksError(ValueError):
    """Records the marks cannot be read from. The message says what is missing."""


def read_jsonl(path: Path) -> List[dict]:
    if not path.is_file():
        raise MarksError(f"{path} is not there")
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def poses_of(trace: Iterable[dict], name: str) -> List[Tuple[float, float, float, float]]:
    """(t, east, north, up) of one body, in time order."""
    return sorted((float(line["t"]), float(line["e"]), float(line["n"]), float(line["u"])) for line in trace if line.get("pose") == name)


def pose_at(poses: List[Tuple[float, float, float, float]], t: float) -> Tuple[float, float, float, float]:
    """The pose nearest a time."""
    if not poses:
        raise MarksError("no poses in the trace")
    return min(poses, key=lambda pose: abs(pose[0] - t))


def events_of(trace: Iterable[dict], name: str) -> List[dict]:
    return sorted((line for line in trace if line.get("event") == name), key=lambda line: line["t"])


def range_faults(gps_events: Iterable[dict]) -> List[Tuple[float, Optional[float], float]]:
    """(from, until, scale) of each rangefinder fault that was made, in sim time; `until` None when it was never undone.

    A fault ends at the next change to the rangefinder, whether that is its own end or another fault's start.
    """
    changes = sorted((float(line["t"]), line.get("what"), line.get("scale")) for line in gps_events if line.get("event") == "rangefinder" and line.get("what") in ("on", "off"))
    faults = []
    for index, (t, what, scale) in enumerate(changes):
        if what == "on":
            faults.append((t, changes[index + 1][0] if index + 1 < len(changes) else None, float(scale)))
    return faults


def survey_marks(trace: List[dict], gps_events: List[dict], mark_m: float = HEIGHT_MARK_M) -> dict:
    """How far the true height fell after the last rangefinder fault began, while the survey was still flown."""
    faults = range_faults(gps_events)
    if not faults:
        raise MarksError("no rangefinder fault was made in this flight (gps_events.jsonl)")
    lost_at, lost_until, scale = faults[-1]
    vehicle = poses_of(trace, "vehicle")
    over = next((float(event["t"]) for event in events_of(trace, "mode") if event["t"] > lost_at and event.get("mode") != "GUIDED"), None)
    disarmed = next((float(event["t"]) for event in events_of(trace, "disarmed") if event["t"] > lost_at), None)
    until = min(t for t in (over, disarmed, vehicle[-1][0] if vehicle else None) if t is not None)
    at_loss = pose_at(vehicle, lost_at)
    after = [pose for pose in vehicle if lost_at <= pose[0] <= until]
    lowest = min(after, key=lambda pose: pose[3])
    highest = max(after, key=lambda pose: pose[3])
    fell = at_loss[3] - lowest[3]
    return {
        "lost_at_s": round(lost_at, 3),
        "lost_for_s": None if lost_until is None else round(lost_until - lost_at, 3),
        "scale": scale,
        "height_at_loss_m": round(at_loss[3], 3),
        "judged_until_s": round(until, 3),
        "judged_until": "the mode left GUIDED" if until == over else "the flight's end",
        "lowest_m": round(lowest[3], 3),
        "lowest_after_s": round(lowest[0] - lost_at, 3),
        "highest_m": round(highest[3], 3),
        "fell_m": round(fell, 3),
        "mark_m": mark_m,
        "passed": fell <= mark_m,
    }


def _horizontal(a: Tuple[float, float, float, float], b: Tuple[float, float, float, float]) -> float:
    return math.hypot(a[1] - b[1], a[2] - b[2])


def recovery_marks(trace: List[dict], bridge: List[dict], gps_events: Iterable[dict] = (), bucket: str = "bucket", mark_m: float = LANDING_MARK_M) -> dict:
    """Where the vehicle landed from the bucket it had set down, and whether the bucket stayed there."""
    vehicle, body = poses_of(trace, "vehicle"), poses_of(trace, bucket)
    released = [float(line["t"]) for line in bridge if line.get("event") == "bucket_released"]
    if not released:
        raise MarksError("the gripper never let the bucket go in this flight (payload_bridge.jsonl has no bucket_released)")
    if not body:
        raise MarksError(f"no poses of {bucket!r} in the trace")
    released_at = released[-1]
    disarmed = next((float(event["t"]) for event in events_of(trace, "disarmed") if event["t"] > released_at), None)
    landed = pose_at(vehicle, disarmed) if disarmed is not None else None
    set_down, at_end = pose_at(body, released_at + BUCKET_SETTLE_S), body[-1]
    moved = math.dist(set_down[1:], at_end[1:])
    at_release = pose_at(vehicle, released_at)
    near = [pose for pose in vehicle if pose[0] >= released_at and _horizontal(pose, pose_at(body, pose[0])) <= NEAR_BUCKET_M]
    lowest_near = min(near, key=lambda pose: pose[3]) if near else None
    from_bucket = None if landed is None else _horizontal(landed, at_end)
    marks = {
        "released_at_s": round(released_at, 3),
        "vehicle_height_at_release_m": round(at_release[3], 3),
        "bucket_set_down_at": [round(value, 3) for value in set_down[1:]],
        "bucket_at_end": [round(value, 3) for value in at_end[1:]],
        "bucket_moved_m": round(moved, 3),
        "lowest_within_1m_of_bucket_m": None if lowest_near is None else round(lowest_near[3], 3),
        "lowest_within_1m_after_release_s": None if lowest_near is None else round(lowest_near[0] - released_at, 3),
        "left_the_bucket_after_s": None if not near else round(max(pose[0] for pose in near) - released_at, 3),
        "disarmed_at_s": disarmed,
        "landed_at": None if landed is None else [round(value, 3) for value in landed[1:]],
        "landed_from_bucket_m": None if from_bucket is None else round(from_bucket, 3),
        "mark_m": mark_m,
        "passed": from_bucket is not None and from_bucket >= mark_m and moved <= BUCKET_MOVED_M,
    }
    holds = []
    for lost_at, lost_until, scale in range_faults(gps_events):
        during = [pose for pose in vehicle if lost_at <= pose[0] <= (lost_until if lost_until is not None else vehicle[-1][0])]
        if not during:
            continue
        first = during[0]
        holds.append(
            {
                "lost_at_s": round(lost_at, 3),
                "lost_after_release_s": round(lost_at - released_at, 3),
                "lost_for_s": None if lost_until is None else round(lost_until - lost_at, 3),
                "scale": scale,
                "height_at_loss_m": round(first[3], 3),
                "lowest_m": round(min(pose[3] for pose in during), 3),
                "highest_m": round(max(pose[3] for pose in during), 3),
                "furthest_from_where_it_was_m": round(max(_horizontal(pose, first) for pose in during), 3),
                "from_bucket_at_loss_m": round(_horizontal(first, pose_at(body, first[0])), 3),
            }
        )
    if holds:
        marks["rangefinder_lost"] = holds
    return marks


def mode_marks(messages: Iterable[Tuple[float, int, int, str, object]]) -> dict:
    """The requests for a mode and the upload answers among (wall time, system, component, kind, value) in time order.

    kind MODE: the flight controller's heartbeat, value its mode's name. REQUEST: somebody asked for the mode
    named. UPLOAD_ANSWER: the flight controller answered a mission upload, value its MISSION_ACK's result (0 is
    accepted).
    """
    mode: Optional[str] = None
    asked_since: List[str] = []  # modes asked for since the last heartbeat
    requests, uploads, waiting = [], [], []
    for wall, system, component, kind, value in messages:
        if kind == MODE:
            mode, asked_since = str(value), []
            for request in waiting:
                request["mode_after"] = mode
            waiting = []
        elif kind == REQUEST:
            others = [name for name in asked_since if name != mode]
            request = {"wall": wall, "from": [system, component], "asked": str(value), "mode_before": mode, "asked_since_that_heartbeat": others, "mode_after": None}
            requests.append(request)
            waiting.append(request)
            asked_since.append(str(value))
        elif kind == UPLOAD_ANSWER:
            uploads.append({"wall": wall, "result": value, "mode": mode, "asked_since_that_heartbeat": [name for name in asked_since if name != mode]})
    out_of_guided = [request for request in requests if request["asked"] == "AUTO" and (request["mode_before"] != "GUIDED" or request["asked_since_that_heartbeat"])]
    return {"requests": requests, "uploads": uploads, "auto_requests": sum(1 for request in requests if request["asked"] == "AUTO"), "auto_out_of_guided": len(out_of_guided), "passed": not out_of_guided}


def read_tlog(path: Path):
    """The modes, mode requests and upload answers in a MAVLink log, as mode_marks takes them. Needs pymavlink."""
    from pymavlink import mavutil

    log = mavutil.mavlink_connection(str(path))
    while True:
        message = log.recv_match()
        if message is None:
            return
        kind = message.get_type()
        who = (message._timestamp, int(message.get_srcSystem()), int(message.get_srcComponent()))
        if kind == "HEARTBEAT" and message.autopilot == AUTOPILOT and who[2] == AUTOPILOT_COMPONENT:
            yield (*who, MODE, COPTER_MODES.get(int(message.custom_mode), str(message.custom_mode)))
        elif kind == "SET_MODE":
            yield (*who, REQUEST, COPTER_MODES.get(int(message.custom_mode), str(message.custom_mode)))
        elif kind in ("COMMAND_LONG", "COMMAND_INT") and int(message.command) == DO_SET_MODE:
            yield (*who, REQUEST, COPTER_MODES.get(int(message.param2), str(message.param2)))
        elif kind == "MISSION_ACK" and who[2] == AUTOPILOT_COMPONENT and int(getattr(message, "mission_type", 0)) == 0:
            yield (*who, UPLOAD_ANSWER, int(message.type))


def sim_time_at(trace: Iterable[dict], wall: float) -> Optional[float]:
    """The sim time at a wall-clock time, between the trace's clock marks; None outside them."""
    marks = [(float(line["t"]), float(line["wall"])) for line in events_of(trace, "clock")]
    for (t0, w0), (t1, w1) in zip(marks, marks[1:]):
        if w0 <= wall <= w1:
            return t0 if w1 == w0 else t0 + (t1 - t0) * (wall - w0) / (w1 - w0)
    return None


def in_the_flight(messages: Iterable[Tuple[float, int, int, str, object]], trace: List[dict]) -> List[Tuple[float, int, int, str, object]]:
    """The messages from the arming to the disarming the trace records, their wall time replaced by seconds since arming (sim time)."""
    armed = next((float(event["t"]) for event in events_of(trace, "armed")), None)
    if armed is None:
        raise MarksError("the vehicle never armed in this flight")
    ended = next((float(event["t"]) for event in events_of(trace, "disarmed") if event["t"] > armed), math.inf)
    kept = []
    for wall, system, component, kind, value in messages:
        t = sim_time_at(trace, wall)
        if t is not None and armed <= t <= ended:
            kept.append((round(t - armed, 3), system, component, kind, value))
    return kept


def main(argv: Optional[List[str]] = None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) < 2 or argv[0] not in ("survey", "recovery", "mode") or len(argv) != (3 if argv[0] == "mode" else 2):
        print(__doc__.strip().split("\n\n")[1], file=sys.stderr)
        return 2
    what, run_dir = argv[0], Path(argv[1])
    try:
        trace = read_jsonl(run_dir / "trace.jsonl")
        events_file = run_dir / "gps_events.jsonl"
        gps_events = read_jsonl(events_file) if events_file.is_file() else []
        if what == "survey":
            marks = survey_marks(trace, gps_events)
        elif what == "recovery":
            marks = recovery_marks(trace, read_jsonl(run_dir / "payload_bridge.jsonl"), gps_events)
        else:
            marks = mode_marks(in_the_flight(read_tlog(Path(argv[2])), trace))
            for item in marks["requests"] + marks["uploads"]:
                item["since_arm_s"] = item.pop("wall")
    except MarksError as problem:
        print(f"safety_marks: {problem}", file=sys.stderr)
        return 2
    except Exception as problem:  # noqa: BLE001  (a log that cannot be read, or no pymavlink here)
        print(f"safety_marks: {type(problem).__name__}: {problem}", file=sys.stderr)
        return 2
    text = json.dumps(marks, indent=2)
    (run_dir / f"safety_marks_{what}.json").write_text(text + "\n")
    print(text)
    return 0 if marks["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
