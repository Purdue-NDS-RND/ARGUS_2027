#!/usr/bin/env python3
"""A flight's dataflash log through the position step follower: what it would have followed, against what the position did. No ROS.

  python3 sim/step_replay.py <log.BIN>... [--json <file>]

The follower (drone_mission_core/position_step.py) is given what MAVROS would have given it: the local position and
velocity the vehicle flew on. In the log those are PSCN and PSCE (the position controller's own record, PN, PE, VN,
VE, about ten times a second); MAVROS's pose and velocity are the same two numbers at 30 Hz. Each pair goes in with
the mean of the velocities at its two ends, as PositionStepGuard gives it.

What the position really stepped is read against the simulator (SIM2): how far the position flown on stood from
the true one, less how far it stood in the second before the step began.

For each log, one row per step followed:

  began            the log's time, and whether a GPS fault was on (from its start to SETTLE_S after its end:
                   EKF3 is still coming back until then, as sim/ekf_log.py has it). A step outside one is said.
  largest          the furthest the frame stood from where the step began
  followed, really the shift followed when the frame came to rest, and what the position had really stepped by then
  the pair rule    what estimator_feed.PositionResetDetector, which looks at one pair of poses at a time and ignores
                   under 0.5 m, makes of the same samples

and for the whole log the shift followed in all against the real one at the log's end, which also has whatever the
position drifted, slowly, after its steps: that is not followed, and the row says how much it was.

A log with no step followed has one row saying so. Exit 1 when:

  - a step began outside a GPS fault (a fault runs to SETTLE_S after its end: a 10 s glitch is given up on by EKF3
    as it ends, and a step that stays is taken back 10 s after it is removed);
  - the shift followed is more than WITHIN_M from the real one when the frame came to rest, or at the log's end;
  - the position really stepped (MISSED_M or more within a second, against the simulator) and nothing was followed
    then;
  - there is no simulator position to hold a step against.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

SIM_DIR = Path(__file__).resolve().parent
sys.path[:0] = [str(SIM_DIR), str(SIM_DIR.parent / "src" / "drone_mission_core")]

import ekf_log  # noqa: E402
from drone_mission_core import position_step  # noqa: E402
from drone_mission_core.estimator_feed import PositionResetDetector  # noqa: E402

dataflash_params = ekf_log.dataflash_params

WITHIN_M = 0.3  # the shift followed against the real step, when the frame came to rest and at the log's end
MISSED_M = 0.5  # the position this far, within a second, from where it stood against the simulator: a step (the follower's START_M)
BEFORE_S = 1.0  # "before the step": the median over this long
S = 1_000_000_000

Sample = Tuple[float, float, float, float, float]  # s, east, north, east velocity, north velocity


def read_flight(path) -> Tuple[List[Sample], List[Tuple[float, float, float]], List[Tuple[float, float]], Optional[int]]:
    """The position and velocity flown on, the simulator's position (s, east, north), the GPS faults, and AHRS_EKF_TYPE."""
    north: List[Tuple[float, float, float]] = []
    east: List[Tuple[float, float, float]] = []
    truth: List[Tuple[float, float, float]] = []
    log = ekf_log.EkfLog()
    last: Dict[str, float] = {}
    for name, row in dataflash_params.messages(path, ("PARM", "PSCN", "PSCE", "SIM2")):
        t = float(row.get("TimeUS", 0)) * 1.0e-6
        log.last_s = max(log.last_s, t)
        if name == "PARM":
            parameter, value = dataflash_params._text(row["Name"]), float(row["Value"])
            if parameter not in log.params:
                log.params[parameter] = value
            elif last[parameter] != value:
                log.changes.append((t, parameter, value))
            last[parameter] = value
        elif name == "PSCN" and "PN" in row:
            north.append((t, float(row["PN"]), float(row["VN"])))
        elif name == "PSCE" and "PE" in row:
            east.append((t, float(row["PE"]), float(row["VE"])))
        elif name == "SIM2" and "PN" in row:
            truth.append((t, float(row["PE"]), float(row["PN"])))
    flown = [(n[0], e[1], n[1], e[2], n[2]) for n, e in zip(north, east) if abs(n[0] - e[0]) < 0.01]
    return flown, truth, ekf_log.fault_windows(log), ekf_log.ekf_type(log)


def _offsets(flown: List[Sample], truth: List[Tuple[float, float, float]]) -> List[Tuple[float, float, float]]:
    """(s, east, north) the position flown on stood from the simulator's, at each sample of the position."""
    out, index = [], 0
    for t, east, north, _ve, _vn in flown:
        while index + 1 < len(truth) and abs(truth[index + 1][0] - t) <= abs(truth[index][0] - t):
            index += 1
        if truth and abs(truth[index][0] - t) <= 0.05:
            out.append((t, east - truth[index][1], north - truth[index][2]))
    return out


def _median(values: List[float]) -> float:
    ordered = sorted(values)
    return ordered[len(ordered) // 2] if len(ordered) % 2 else 0.5 * (ordered[len(ordered) // 2 - 1] + ordered[len(ordered) // 2])


def _offset_at(offsets: List[Tuple[float, float, float]], start_s: float, end_s: float) -> Optional[Tuple[float, float]]:
    inside = [entry for entry in offsets if start_s <= entry[0] <= end_s]
    if not inside:
        return None
    return _median([entry[1] for entry in inside]), _median([entry[2] for entry in inside])


def replay(flown: List[Sample], truth: List[Tuple[float, float, float]], faults: List[Tuple[float, float]]) -> dict:
    """The follower over one flight's samples. See the module text for what comes back."""
    follower = position_step.StepFollower()
    pair_rule, pair_kept = PositionResetDetector(), [0.0, 0.0]
    offsets = _offsets(flown, truth)
    steps: List[dict] = []
    open_step: Optional[dict] = None
    previous: Optional[Sample] = None
    for sample in flown:
        t, east, north, ve, vn = sample
        stamp_ns = int(round(t * S))
        velocity = (ve, vn) if previous is None else (0.5 * (ve + previous[3]), 0.5 * (vn + previous[4]))
        was = follower.state(stamp_ns)
        follower.add(stamp_ns, (east, north), velocity)
        kept = pair_rule.add(stamp_ns, (east, north), velocity)
        if kept is not None:
            pair_kept = [pair_kept[0] + kept[0], pair_kept[1] + kept[1]]
        now = follower.state(stamp_ns)
        if now.steps > was.steps:
            before = _offset_at(offsets, t - BEFORE_S - 0.05, previous[0] if previous is not None else t)
            in_fault = any(start <= t <= end + ekf_log.SETTLE_S for start, end in faults)
            open_step = {"began_s": round(t, 2), "in_a_gps_fault": in_fault, "_before": before, "_pair_before": tuple(pair_kept) if kept is None else (pair_kept[0] - kept[0], pair_kept[1] - kept[1])}
            steps.append(open_step)
        if open_step is not None and was.following and not now.following:
            record = follower.last_step
            after = _offset_at(offsets, t - 0.01, t + 0.01)
            before = open_step.pop("_before")
            pair_before = open_step.pop("_pair_before")
            really = None if after is None or before is None else (after[0] - before[0], after[1] - before[1])
            open_step.update(
                settled_s=round(t, 2),
                largest_m=round(record.largest_m, 3),
                followed_en=[round(record.shift[0], 3), round(record.shift[1], 3)],
                really_en=None if really is None else [round(really[0], 3), round(really[1], 3)],
                apart_m=None if really is None else round(math.hypot(record.shift[0] - really[0], record.shift[1] - really[1]), 3),
                pair_rule_en=[round(pair_kept[0] - pair_before[0], 3), round(pair_kept[1] - pair_before[1], 3)],
                lost=now.lost,
            )
            open_step = None
        previous = sample
    for step in steps:  # a step still being followed when the log ended, or one that could not be followed
        step.pop("_before", None)
        step.pop("_pair_before", None)
    # Steps the position really made (against the simulator) while nothing was being followed.
    missed: List[float] = []
    tail = 0
    for head, (t, east, north) in enumerate(offsets):
        while t - offsets[tail][0] > 1.0:
            tail += 1
        followed_then = any(step["began_s"] - 1.2 <= t <= step.get("settled_s", flown[-1][0]) + 1.2 for step in steps)
        if not followed_then and math.hypot(east - offsets[tail][1], north - offsets[tail][2]) >= MISSED_M and (not missed or t - missed[-1] > 2.0):
            missed.append(t)
    final = follower.state(int(round(flown[-1][0] * S))) if flown else position_step.StepState()
    first = _offset_at(offsets, offsets[0][0], offsets[0][0] + BEFORE_S) if offsets else None
    last = _offset_at(offsets, offsets[-1][0] - BEFORE_S, offsets[-1][0]) if offsets else None
    really_all = None if first is None or last is None else (last[0] - first[0], last[1] - first[1])
    problems = [f"a step began at {step['began_s']:.1f} s, outside any GPS fault" for step in steps if not step["in_a_gps_fault"]]
    problems += [f"the step at {step['began_s']:.1f} s was followed {step['apart_m']:.2f} m from what the position really stepped" for step in steps if (step.get("apart_m") or 0.0) > WITHIN_M]
    problems += [f"the step at {step['began_s']:.1f} s had not come to rest when the log ended" for step in steps if "settled_s" not in step and not final.lost]
    problems += [f"the step at {step['began_s']:.1f} s has no simulator position to be held against" for step in steps if "settled_s" in step and step.get("apart_m") is None]
    problems += [f"the position really stepped at {t:.1f} s and nothing was followed" for t in missed]
    drifted = None if really_all is None else math.hypot(final.shift[0] - really_all[0], final.shift[1] - really_all[1])
    if steps and drifted is None:
        problems.append("no simulator position at the log's ends to hold the shift followed in all against")
    elif drifted is not None and drifted > WITHIN_M:
        problems.append(f"at the log's end the shift followed in all is {drifted:.2f} m from what the position really stepped")
    if final.lost:
        problems.append(f"the follower gave up: {final.lost}")
    return {
        "samples": len(flown),
        "rate_hz": round((len(flown) - 1) / (flown[-1][0] - flown[0][0]), 1) if len(flown) > 1 and flown[-1][0] > flown[0][0] else None,
        "faults": [[round(start, 1), round(end, 1)] for start, end in faults],
        "steps": steps,
        "followed_in_all_en": [round(final.shift[0], 3), round(final.shift[1], 3)],
        "really_at_the_end_en": None if really_all is None else [round(really_all[0], 3), round(really_all[1], 3)],
        "drifted_after_m": None if drifted is None else round(drifted, 3),
        "missed_s": [round(t, 1) for t in missed],
        "pair_rule_in_all_en": [round(pair_kept[0], 3), round(pair_kept[1], 3)],
        "problems": problems,
    }


def replay_log(path) -> dict:
    flown, truth, faults, estimator = read_flight(path)
    report = replay(flown, truth, faults) if flown else {"samples": 0, "steps": [], "problems": ["no PSCN and PSCE in the log"]}
    report.update(log=Path(path).name, ahrs_ekf_type=estimator)
    return report


def _en(pair) -> str:
    return "" if pair is None else f"{pair[0]:+.2f}, {pair[1]:+.2f}"


def render(reports: List[dict]) -> str:
    lines = [
        "| Log | `AHRS_EKF_TYPE` | Step began (s) | In a GPS fault | At rest after (s) | Largest (m) | Followed, east and north (m) | Really (m) | Apart (m) | The pair rule kept (m) | Followed in all at the log's end (m) | Really, at the end (m) | Drifted after its steps (m) |",
        "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |",
    ]
    for report in reports:
        whole = f"{_en(report.get('followed_in_all_en'))} | {_en(report.get('really_at_the_end_en'))} | {'' if report.get('drifted_after_m') is None else format(report['drifted_after_m'], '.2f')}"
        if not report["steps"]:
            lines.append(f"| {report['log']} | {report.get('ahrs_ekf_type')} | none | | | | | | | {_en(report.get('pair_rule_in_all_en'))} | {whole} |")
        for step in report["steps"]:
            rest = "" if "settled_s" not in step else f"{step['settled_s'] - step['began_s']:.1f}"
            apart = "" if step.get("apart_m") is None else f"{step['apart_m']:.2f}"
            lines.append(
                f"| {report['log']} | {report.get('ahrs_ekf_type')} | {step['began_s']:.1f} | {'yes' if step['in_a_gps_fault'] else '**no**'} | {rest} | "
                f"{'' if 'largest_m' not in step else format(step['largest_m'], '.2f')} | {_en(step.get('followed_en'))} | {_en(step.get('really_en'))} | {apart} | {_en(step.get('pair_rule_en'))} | {whole} |"
            )
    return "\n".join(lines)


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("logs", nargs="+", type=Path)
    parser.add_argument("--json", type=Path, help="also write every report here")
    args = parser.parse_args(argv)
    reports = [replay_log(path) for path in args.logs]
    print(render(reports))
    steps = [step for report in reports for step in report["steps"]]
    problems = [f"{report['log']}: {problem}" for report in reports for problem in report["problems"]]
    apart = [step["apart_m"] for step in steps if step.get("apart_m") is not None]
    print(f"\n{len(reports)} log(s), {len(steps)} step(s) followed, {sum(1 for step in steps if not step['in_a_gps_fault'])} outside a GPS fault; "
          f"followed within {max(apart):.2f} m of the real step at rest" if apart else f"\n{len(reports)} log(s), no step followed")  # fmt: skip
    for problem in problems:
        print(f"PROBLEM {problem}")
    if args.json:
        args.json.write_text(json.dumps(reports, indent=2) + "\n")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
