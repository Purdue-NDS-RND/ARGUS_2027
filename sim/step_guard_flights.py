#!/usr/bin/env python3
"""Flights with the position step guard on, one row each: what the local position did, what the mission followed, and what the vehicle did. No ROS.

  python3 sim/step_guard_flights.py <suite or run folder>... [--logs <dataflash folder>] [--json <file>]

For each flight of sim/run_scenarios.sh:

  from sim/recovery_ekf.py      the result, the points, how far from the true return point the bucket was set down
                                (the judge's distance, from the simulator's poses), LOST_TARGETs, failed side checks
  from the dataflash log        every step of the local position the vehicle flew on (PSCN, PSCE against SIM2, as
                                sim/step_replay.py reads them): when, in which state of the mission, how far the frame
                                stood from where it had been at its furthest and once it was at rest; and how far the
                                vehicle itself went over the ground in the RESPONSE_S after the step began (and in the
                                RESPONSE_S before, for comparison), from the simulator's position (SIM)
  from launch.log               what the mission's guard said: each "position step followed" line with the shift it
                                followed, and a frame it gave up on

Beside each step is what the vehicle did in the RESPONSE_S after it: its top speed (SIM2), its largest lean (ATT) and
its height above where it stood when the log began (SIM2). A step is called a slide when it was 1 m or more at its
furthest and came to rest less than half of that from where it began (the replay's own settling is not asked for: ArduPilot
logs no PSCN while Guided flies an attitude, so a log flown with the hold has a gap there). A line of ArduPilot's own that says "Crash" is
in the row whatever the run's status: a flight marked INVALID for another reason may be a vehicle on the ground.

and the mark, flight by flight:

  flew      ArduPilot never said "Crash"
  moved     the vehicle went no more than MOVED_M over the ground in the RESPONSE_S after each step
  bucket    the bucket was set down within BUCKET_M of the true return point
  quiet     in a flight with no GPS fault, the guard followed nothing

A step is the dataflash log's (the position really stepped); the shift beside it is the mission's own, by the order
they came in. A flight whose log has a step the mission never followed, or the other way round, says so.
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
import recovery_ekf  # noqa: E402
import step_replay  # noqa: E402

MOVED_M = 0.3
BUCKET_M = 0.5
RESPONSE_S = recovery_ekf.RESPONSE_S
FOLLOWED = re.compile(r"\[(\d+\.\d+)\] \[mission_executor\]: \[\w+\] position step followed: the local frame moved east ([+-]\d+\.\d+) m, north ([+-]\d+\.\d+) m \(in all east ([+-]\d+\.\d+) m, north ([+-]\d+\.\d+) m\)")
GAVE_UP = re.compile(r"\[(\d+\.\d+)\] \[mission_executor\]: \[\w+\] position step: the local position can no longer be followed \((.*)\): it is no position")


def guard_lines(text: str, clock) -> dict:
    """What the mission's guard said in launch.log: the shifts it followed, in order, and why it gave up (or "")."""
    followed = []
    for match in FOLLOWED.finditer(text):
        wall, east, north, all_east, all_north = (float(value) for value in match.groups())
        followed.append({"sim_s": recovery_ekf.to_sim(clock, wall), "step_en": [east, north], "in_all_en": [all_east, all_north]})
    gave_up = GAVE_UP.search(text)
    return {"followed": followed, "gave_up": "" if gave_up is None else gave_up.group(2)}


def vehicle_after(path: Path, steps_s: List[float]) -> Tuple[List[dict], List[str]]:
    """For each step (dataflash seconds): the vehicle's top speed, largest lean and height in the RESPONSE_S after. And every "Crash" line."""
    speed, lean, height, crashes = [], [], [], []
    ground = None
    for name, row in step_replay.dataflash_params.messages(path, ("SIM2", "ATT", "MSG")):
        t = float(row.get("TimeUS", 0)) * 1.0e-6
        if name == "MSG":
            text = step_replay.dataflash_params._text(row.get("Message", b""))
            if "Crash" in text:
                crashes.append(f"{t:.1f} s: {text}")
        elif not any(at <= t <= at + RESPONSE_S for at in steps_s) and ground is not None:
            continue
        elif name == "SIM2" and "PD" in row:
            ground = -float(row["PD"]) if ground is None else ground
            speed.append((t, math.hypot(float(row.get("VN", 0.0)), float(row.get("VE", 0.0)))))
            height.append((t, -float(row["PD"]) - ground))
        elif name == "ATT" and "Roll" in row:
            lean.append((t, math.degrees(math.acos(max(-1.0, min(1.0, math.cos(math.radians(float(row["Roll"]))) * math.cos(math.radians(float(row["Pitch"])))))))))
    out = []
    for at in steps_s:
        def most(samples):
            found = [value for t, value in samples if at <= t <= at + RESPONSE_S]
            return max(found) if found else None
        first = [value for t, value in height if at <= t <= at + RESPONSE_S]
        out.append({"top_speed_mps": most(speed), "largest_lean_deg": most(lean), "height_m": first[0] if first else None})
    return out, crashes


def flight(run_dir: Path, logs_dir: Path = ekf_log.SITL_LOGS) -> dict:
    run_dir = Path(run_dir)
    row = recovery_ekf.flight_row(run_dir, logs_dir)
    clock, _released = recovery_ekf.read_trace(run_dir / "trace.jsonl")
    try:
        text = (run_dir / "launch.log").read_text(errors="replace")
    except OSError:
        text = ""
    changes = recovery_ekf.state_changes(text, clock)
    said = guard_lines(text, clock)
    out = {
        "run": row["run"], "scenario": row["scenario"], "seed": row["seed"], "status": row["status"], "reason": row["reason"], "points": row["points"],
        "bucket_from_return_m": row["set_down_from_return_m"], "lost_target": row["lost_target"], "failed_checks": row["failed_checks"], "log": row["log"],
        "ahrs_ekf_type": row["ahrs_ekf_type"], "gps_faults": 0, "steps": [], "followed": said["followed"], "gave_up": said["gave_up"], "problems": [], "crashes": [],
    }  # fmt: skip
    if row["log"] is None:
        out["problems"].append(row["problem"] or "no flight log")
    else:
        path = Path(logs_dir) / row["log"]
        replayed = step_replay.replay_log(path)
        truth = ekf_log.read_log(path).truth
        out["gps_faults"] = len(replayed.get("faults") or [])
        ahead = row["log_ahead_s"]
        did, out["crashes"] = vehicle_after(path, [step["began_s"] for step in replayed["steps"]])
        for index, step in enumerate(replayed["steps"]):
            after, before = recovery_ekf.vehicle_moved(truth, step["began_s"])
            mine = said["followed"][index] if index < len(said["followed"]) else None
            really = step.get("really_en")
            out["steps"].append(
                {
                    "began_log_s": step["began_s"],
                    "state": None if ahead is None else recovery_ekf.state_at(changes, step["began_s"] - ahead),
                    "in_a_gps_fault": step["in_a_gps_fault"],
                    "largest_m": step.get("largest_m"),
                    "really_en": really,
                    "mission_followed_en": None if mine is None else mine["step_en"],
                    "apart_m": None if mine is None or really is None else round(math.hypot(mine["step_en"][0] - really[0], mine["step_en"][1] - really[1]), 3),
                    "vehicle_moved_after_m": after,
                    "vehicle_moved_before_m": before,
                    "slid": bool(really is not None and step.get("largest_m") and step["largest_m"] >= 1.0 and math.hypot(*really) <= 0.5 * step["largest_m"]),
                    **did[index],
                }
            )
        if len(said["followed"]) != len(replayed["steps"]):
            out["problems"].append(f"the log has {len(replayed['steps'])} step(s) of the local position and the mission followed {len(said['followed'])}")
    moved = [step["vehicle_moved_after_m"] for step in out["steps"] if step["vehicle_moved_after_m"] is not None]
    out["mark"] = {
        "flew": not out["crashes"],
        "moved": None if not out["steps"] else (len(moved) == len(out["steps"]) and max(moved) <= MOVED_M),
        "bucket": None if out["bucket_from_return_m"] is None else out["bucket_from_return_m"] <= BUCKET_M,
        "quiet": None if out["gps_faults"] else (not out["followed"] and not out["gave_up"]),
    }
    return out


def _en(pair) -> str:
    return "n/a" if pair is None else f"{pair[0]:+.2f}, {pair[1]:+.2f}"


def _m(value, digits: int = 2) -> str:
    return "n/a" if value is None else f"{value:.{digits}f}"


def _mark(mark: dict) -> str:
    words = {"flew": "no crash", "moved": f"moved at most {MOVED_M:g} m", "bucket": f"bucket within {BUCKET_M:g} m", "quiet": "nothing followed with no fault"}
    said = [f"{'**met**' if passed else '**MISSED**'}: {words[name]}" for name, passed in mark.items() if passed is not None]
    return "; ".join(said) or "nothing to judge"


def render(flights: List[dict]) -> str:
    lines = [
        f"| Flight | Seed | Result | Points | Bucket from the true return point (m) | Step of the local position: state, furthest (m) | Really, at rest: east, north (m) | The mission followed (m) | Apart (m) | The vehicle itself moved, {RESPONSE_S:g} s after / before (m) | In those {RESPONSE_S:g} s: top speed (m/s), largest lean (degrees), height (m) | `LOST_TARGET` | Side checks that failed | Log | The mark |",
        "|" + " --- |" * 15,
    ]
    for item in flights:
        result = str(item["status"]) + (f": {item['reason']}" if item["reason"] else "")
        head = [item["scenario"], item["seed"], result, _m(item["points"]), _m(item["bucket_from_return_m"], 3)]
        notes = "; ".join([f"**ArduPilot: {crash}**" for crash in item["crashes"]] + item["problems"] + ([f"the guard gave up: {item['gave_up']}"] if item["gave_up"] else []))
        tail = [item["lost_target"], "; ".join(item["failed_checks"]) or "none", item["log"] or "none", _mark(item["mark"]) + (f" ({notes})" if notes else "")]
        steps = item["steps"] or [None]
        for index, step in enumerate(steps):
            if step is None:
                middle = ["none" if not item["followed"] else "none in the log", "", _en(item["followed"][0]["step_en"]) if item["followed"] else "nothing", "", "", ""]
            else:
                middle = [
                    f"{step['state'] or 'n/a'}, {_m(step['largest_m'])}" + (" (a slide)" if step["slid"] else "") + ("" if step["in_a_gps_fault"] else " (**outside any GPS fault**)"),
                    _en(step["really_en"]), _en(step["mission_followed_en"]), _m(step["apart_m"]),
                    f"{_m(step['vehicle_moved_after_m'])} / {_m(step['vehicle_moved_before_m'])}",
                    f"{_m(step['top_speed_mps'])}, {_m(step['largest_lean_deg'], 1)}, {_m(step['height_m'], 1)}",
                ]  # fmt: skip
            cells = (head if index == 0 else ["", "", "", "", ""]) + middle + (tail if index == 0 else ["", "", "", ""])
            assert len(cells) == 15
            lines.append("| " + " | ".join("n/a" if cell is None else str(cell) for cell in cells) + " |")
    return "\n".join(lines)


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("folders", nargs="+", type=Path, help="suite folders (or run folders) from sim/run_scenarios.sh")
    parser.add_argument("--logs", type=Path, default=ekf_log.SITL_LOGS, help="SITL's dataflash folder (default sim/.state/sitl/logs)")
    parser.add_argument("--json", type=Path, help="also write every row here")
    args = parser.parse_args(argv)
    flights = [flight(folder, args.logs) for folder in recovery_ekf.run_folders(args.folders)]
    print(render(flights))
    missed = sum(1 for item in flights if False in item["mark"].values())
    print(f"\n{len(flights)} flight(s): the mark met in {len(flights) - missed}, missed in {missed}")
    if args.json:
        args.json.write_text(json.dumps({"flights": flights}, indent=2) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
