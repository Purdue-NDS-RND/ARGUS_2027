#!/usr/bin/env python3
"""A recovery flight in one row: its result, and the position it flew on against the simulator's. No ROS.

  python3 sim/recovery_ekf.py <suite or run folder>... [--logs <dataflash folder>] [--json <file>]

For each flight of sim/run_scenarios.sh, from its run folder and the dataflash
log its ekf_readback.json names:

  result.json, score.json   status, points, the bucket's distance from the return point, the failed side checks
  launch.log                the mission's states (their stamps are wall-clock), so its descents and LOST_TARGETs
  trace.jsonl               the sim clock against the wall clock every 5 s, and when the bucket was let go
  gps_events.json           when the first GPS change was made, in sim time
  the dataflash log         AHRS_EKF_TYPE, FLOW_TYPE, the EKF's source set, optical flow taken in (sim/ekf_log.py
                            sources), POS against SIM, and what POS did through each GPS fault (ekf_log.py glitches)

POS is the position the vehicle flies on: EKF3's on `--estimator ekf3`, the
simulator's own on the default (where every distance here is 0). "Descent" is
the time the mission spent in CONE_DESCENT, every stay added together; "set
down" is the SET_DOWN_S before the bucket was let go. A jump is "during" the
fault, "as it ended" (within AS_IT_ENDED_S of the end) or "after". Beside a
jump is how far the vehicle itself (SIM) went from where it was at the jump in
the RESPONSE_S after it, and in the RESPONSE_S before it for comparison, and
when ArduPilot said "EKF3 lane switch" between the fault's start and the
settling time after its end (ekf_log.SETTLE_S), in seconds from the start.

The dataflash log's clock is set against the sim's by the first GPS change
(the time gps_events.json gives it, which is once the flight controller has
confirmed it, against the time the log has the parameter changing), and
checked by the last one: a difference over CLOCK_DRIFT_S between the two is
said. With no GPS change nothing sets the clock, and the row gives no
distance in the descent or at the set-down and says why.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from pathlib import Path
from typing import List, Optional, Tuple

SIM_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SIM_DIR))

import ekf_log  # noqa: E402

dataflash_params = ekf_log.dataflash_params  # the log reader in tools/, as ekf_log has it

STATE_LINE = re.compile(r"\[(\d+\.\d+)\] \[mission_executor\]: \[(\w+)\] State: (\w+) -> (\w+)")
DESCENT, LOST = "CONE_DESCENT", "LOST_TARGET"
SET_DOWN_S = 1.0  # "at the set-down": this long, up to the moment the bucket was let go
AS_IT_ENDED_S = 0.5  # a jump within this of the fault's end came as it ended
LANE_SWITCH = "EKF3 lane switch"
RESPONSE_S = 3.0  # how long after a jump the vehicle's own movement is looked at
CLOCK_DRIFT_S = 0.5  # the log's clock against the sim's, at the last GPS change against the first: more than this is said


def _json(path: Path):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, json.JSONDecodeError):
        return None


def read_trace(path: Path) -> Tuple[List[Tuple[float, float]], Optional[float]]:
    """The trace's clock points as (wall, sim seconds), and the sim time the bucket was first let go."""
    clock, released = [], None
    try:
        lines = Path(path).read_text().splitlines()
    except OSError:
        return clock, released
    for line in lines:
        if '"event"' not in line:
            continue
        try:
            item = json.loads(line)
        except json.JSONDecodeError:
            continue
        if item.get("event") == "clock":
            clock.append((float(item["wall"]), float(item["t"])))
        elif item.get("event") == "release" and released is None:
            released = float(item["t"])
    return sorted(clock), released


def to_sim(clock: List[Tuple[float, float]], wall: float) -> Optional[float]:
    """The sim time at a wall-clock time, between the two clock points around it (the nearest two beyond the ends)."""
    if len(clock) < 2:
        return None
    index = 1
    while index < len(clock) - 1 and clock[index][0] < wall:
        index += 1
    (wall_a, sim_a), (wall_b, sim_b) = clock[index - 1], clock[index]
    return sim_a if wall_b == wall_a else sim_a + (wall - wall_a) * (sim_b - sim_a) / (wall_b - wall_a)


def state_changes(text: str, clock: List[Tuple[float, float]]) -> List[Tuple[float, str, str]]:
    """(sim seconds, the state left, the state entered) for every state line of the mission executor."""
    changes = []
    for wall, _mission, before, after in STATE_LINE.findall(text):
        at = to_sim(clock, float(wall))
        if at is not None:
            changes.append((at, before, after))
    return changes


def stays(changes: List[Tuple[float, str, str]], state: str, end_s: float) -> List[Tuple[float, float]]:
    """(from, to) of every stay in `state`; one the log never leaves runs to `end_s`."""
    found, since = [], None
    for at, _before, after in changes:
        if since is not None:
            found.append((since, at))
            since = None
        if after == state:
            since = at
    if since is not None:
        found.append((since, max(since, end_s)))
    return found


def state_at(changes: List[Tuple[float, str, str]], at_s: float) -> Optional[str]:
    current = None
    for at, _before, after in changes:
        if at > at_s:
            break
        current = after
    return current


def when_it_jumped(jump_after_s: Optional[float], fault_s: float) -> str:
    if jump_after_s is None:
        return "no"
    if jump_after_s < fault_s - AS_IT_ENDED_S:
        return "during"
    return "as it ended" if jump_after_s <= fault_s + AS_IT_ENDED_S else "after"


def _distance(errors: List[Tuple[float, float, float]], windows: List[Tuple[float, float]]) -> Optional[dict]:
    """How far the position was from the truth over the windows (dataflash seconds): median, p95 and largest, metres."""
    found = [math.hypot(north, east) for t, north, east in errors if any(start <= t <= end for start, end in windows)]
    if not found:
        return None
    return {"samples": len(found), "median_m": ekf_log._percentile(found, 0.5), "p95_m": ekf_log._percentile(found, 0.95), "max_m": max(found)}


def vehicle_moved(truth: List[Tuple[float, float, float]], at_s: float) -> Tuple[Optional[float], Optional[float]]:
    """How far the vehicle really went from where it was at `at_s` (dataflash seconds): (in the RESPONSE_S after, in the RESPONSE_S before), metres."""
    if not truth:
        return None, None
    _, latitude, longitude = min(truth, key=lambda sample: abs(sample[0] - at_s))
    east_scale = ekf_log.METRES_PER_DEGREE * math.cos(math.radians(latitude))

    def furthest(start: float, end: float) -> Optional[float]:
        found = [math.hypot((lat - latitude) * ekf_log.METRES_PER_DEGREE, (lng - longitude) * east_scale) for t, lat, lng in truth if start <= t <= end]
        return max(found) if found else None

    return furthest(at_s, at_s + RESPONSE_S), furthest(at_s - RESPONSE_S, at_s)


def lane_switches(path: Path) -> List[float]:
    """When ArduPilot said "EKF3 lane switch", in dataflash seconds."""
    return [float(row.get("TimeUS", 0)) * 1.0e-6 for _name, row in dataflash_params.messages(path, ("MSG",)) if LANE_SWITCH in dataflash_params._text(row.get("Message", b""))]


def failed_checks(result: dict) -> List[str]:
    """Every side check of a run's result.json that failed, with what it said, and any failsafe or fence breach."""
    found = []
    for name, check in result.items():
        if isinstance(check, dict) and check.get("passed") is False:
            said = check.get("problems") or ([str(check["problem"])] if check.get("problem") else ["no reason given"])
            found.append(f"{name}: " + "; ".join(str(item) for item in said))
    missing = (result.get("expect_log") or {}).get("missing")
    if missing:
        found.append("expect_log: no line with: " + "; ".join(missing))
    unwanted = (result.get("forbid_log") or {}).get("found")
    if unwanted:
        found.append("forbid_log: a line it must not have: " + "; ".join(unwanted))
    for name in ("failsafes", "fence_breaches"):
        items = result.get(name) or []
        if items:
            found.append(f"{name}: {len(items)} (" + "; ".join(item if isinstance(item, str) else json.dumps(item, sort_keys=True) for item in items) + ")")
    return found


def flight_row(run_dir: Path, logs_dir: Path = ekf_log.SITL_LOGS) -> dict:
    run_dir = Path(run_dir)
    result, score = _json(run_dir / "result.json") or {}, _json(run_dir / "score.json") or {}
    details = score.get("details") or {}
    row = {
        "run": run_dir.name,
        "scenario": result.get("scenario"),
        "seed": result.get("seed"),
        "estimator": result.get("estimator", ekf_log.DEFAULT_ESTIMATOR),
        "status": result.get("status"),
        "reason": result.get("reason") or "",
        "points": result.get("points"),
        "base_points": result.get("base_points"),
        "set_down_from_return_m": details.get("distance_m"),
        "release_height_m": details.get("release_height_m"),
        "released_high": details.get("released_high"),
        "release_limit_m": (score.get("settings") or {}).get("max_release_height_m"),
        "ended_safely": details.get("ended_safely"),
        "failed_checks": failed_checks(result),
        "log": None, "ahrs_ekf_type": None, "flow_type": None, "source_sets": [], "flow_samples": None, "sources_problem": "",
        "log_ahead_s": None, "clock_drift_s": None, "descents": 0, "lost_target": 0, "descent": None, "set_down_m": None, "faults": [], "problem": "",
    }  # fmt: skip
    clock, released = read_trace(run_dir / "trace.jsonl")
    try:
        changes = state_changes((run_dir / "launch.log").read_text(errors="replace"), clock)
    except OSError:
        changes = []
    row["lost_target"] = sum(1 for _at, _before, after in changes if after == LOST)

    names = (_json(run_dir / ekf_log.READBACK_FILE) or {}).get("logs") or []
    if not names:
        row["problem"] = "no flight log is named in ekf_readback.json"
        row["descents"] = sum(1 for _at, _before, after in changes if after == DESCENT)
        return row
    row["log"] = names[-1]
    try:
        log = ekf_log.read_log(Path(logs_dir) / names[-1])
    except OSError as error:
        row["problem"] = f"{names[-1]}: {error}"
        row["descents"] = sum(1 for _at, _before, after in changes if after == DESCENT)
        return row
    found = ekf_log.sources(log)
    row.update(ahrs_ekf_type=ekf_log.ekf_type(log), flow_type=found["flow_type"], source_sets=found["source_sets"], flow_samples=found["flow_samples"], sources_problem=found["problem"])

    # The dataflash clock against the sim's: the first GPS change, as each of them has it, checked by the last.
    made = [change["t"] for change in (_json(run_dir / "gps_events.json") or {}).get("changes") or [] if "t" in change and any(str(name).startswith("SIM_GPS") for name in change.get("set") or {})]
    in_log = [t for t, name, _value in log.changes if name.startswith("SIM_GPS")]
    row["descents"] = sum(1 for _at, _before, after in changes if after == DESCENT)
    if not made or not in_log:
        row["problem"] = "no GPS change to set the log's clock by, so no distance in the descent or at the set-down"
        return row
    ahead = in_log[0] - made[0]
    row["log_ahead_s"], row["clock_drift_s"] = ahead, (in_log[-1] - made[-1]) - ahead
    if abs(row["clock_drift_s"]) > CLOCK_DRIFT_S:
        row["problem"] = f"the log's clock drifts {row['clock_drift_s']:+.2f} s against the sim's between the first GPS change and the last: the windows are that uncertain"

    errors = ekf_log._errors(log)
    descents = stays(changes, DESCENT, log.last_s - ahead)  # sim time: a descent the mission never left runs to the log's end
    row["descent"] = _distance(errors, [(start + ahead, end + ahead) for start, end in descents]) if descents else None
    if released is not None:
        at_release = _distance(errors, [(released + ahead - SET_DOWN_S, released + ahead)])
        row["set_down_m"] = None if at_release is None else at_release["median_m"]
    switched = lane_switches(Path(logs_dir) / names[-1])
    for fault in ekf_log.glitches(log):
        start, length = fault["t_start"], fault["t_end"] - fault["t_start"]
        jump = fault["jump_after_s"]
        moved_after, moved_before = (None, None) if jump is None else vehicle_moved(log.truth, start + jump)
        row["faults"].append(
            {
                "began_sim_s": start - ahead,
                "length_s": length,
                "verdict": fault["verdict"],
                "when": when_it_jumped(jump, length),
                "jump_after_s": jump,
                "largest_step_m": fault["largest_step_m"],
                "off_for_s": fault["off_for_s"],
                "moved_during_m": fault["moved_m"],
                "moved_after_m": fault["moved_after_m"],
                "state_when_it_began": state_at(changes, start - ahead),
                "state_at_the_jump": None if jump is None else state_at(changes, start - ahead + jump),
                "lane_switches_s": [at - start for at in switched if start <= at <= fault["t_end"] + ekf_log.SETTLE_S],
                "vehicle_moved_after_jump_m": moved_after,
                "vehicle_moved_before_jump_m": moved_before,
                "ekf3_own_verdict": fault["ekf3"]["verdict"],
            }
        )
    return row


def run_folders(folders: List[Path]) -> List[Path]:
    """Every run folder under the folders given: a suite folder's runs/*, or the folder itself."""
    found = []
    for folder in folders:
        runs = sorted(path for path in (Path(folder) / "runs").glob("*") if (path / "result.json").is_file())
        found += runs or [Path(folder)]
    return found


def _m(value, digits: int = 2) -> str:
    return "n/a" if value is None else f"{value:.{digits}f}"


def fault_text(fault: dict) -> str:
    began = f"in {fault['state_when_it_began'] or 'no state'}"
    lanes = "; ".join(f"EKF3 switched lanes {at:.1f} s after it began" for at in fault["lane_switches_s"]) or "no lane switch"
    if fault["verdict"] == "jumped":
        return f"{began}: jumped {_m(fault['largest_step_m'])} m {fault['when']} ({_m(fault['jump_after_s'], 1)} s after it began, in {fault['state_at_the_jump'] or 'no state'}), off for {_m(fault['off_for_s'], 1)} s; the vehicle itself moved {_m(fault['vehicle_moved_after_jump_m'])} m in the {RESPONSE_S:g} s after ({_m(fault['vehicle_moved_before_jump_m'])} m in the {RESPONSE_S:g} s before); {lanes}"
    return f"{began}: {fault['verdict']}, moved {_m(fault['moved_during_m'])} m during it and {_m(fault['moved_after_m'])} m after; {lanes}"


HEADER_END = " Not read |"
HEADER = "| Flight | Seed | Result | Points | Bucket from the return point (m) | Log | AHRS_EKF_TYPE | FLOW_TYPE | Source sets | Flow samples | Position from the truth in the descent, median / largest (m) | At the set-down (m) | Through the GPS fault | Descents | LOST_TARGET | Side checks that failed |" + HEADER_END


def render(rows: List[dict]) -> str:
    lines = [HEADER, "|" + " --- |" * HEADER.count("|", 1)]
    for row in rows:
        descent = "n/a" if row["descent"] is None else f"{_m(row['descent']['median_m'])} / {_m(row['descent']['max_m'])}"
        sets = ", ".join(str(item) for item in row["source_sets"]) or "n/a"
        cells = [
            row["scenario"], row["seed"], str(row["status"]) + (f": {row['reason']}" if row["reason"] else ""), _m(row["points"]), _m(row["set_down_from_return_m"], 3),
            row["log"] or "none", row["ahrs_ekf_type"], row["flow_type"], sets, row["flow_samples"],
            descent, _m(row["set_down_m"]), "; ".join(fault_text(fault) for fault in row["faults"]) or "no fault in the log",
            row["descents"], row["lost_target"], "; ".join(row["failed_checks"]) or "none",
            "; ".join(item for item in (row["problem"], row["sources_problem"]) if item) or "nothing",
        ]  # fmt: skip
        lines.append("| " + " | ".join("n/a" if cell is None else str(cell) for cell in cells) + " |")
    return "\n".join(lines)


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Recovery flights, one row each: the result and the position flown on against the simulator's.")
    parser.add_argument("folders", nargs="+", type=Path, help="suite folders (or run folders) from sim/run_scenarios.sh")
    parser.add_argument("--logs", type=Path, default=ekf_log.SITL_LOGS, help="SITL's dataflash folder (default sim/.state/sitl/logs)")
    parser.add_argument("--json", type=Path, help="also write every row here")
    args = parser.parse_args(argv)
    rows = [flight_row(folder, args.logs) for folder in run_folders(args.folders)]
    print(render(rows))
    if args.json:
        args.json.write_text(json.dumps({"flights": rows}, indent=2) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
