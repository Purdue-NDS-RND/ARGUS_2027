#!/usr/bin/env python3
"""EKF3 against the simulator, read from a flight's dataflash log. Standard library only, no ROS.

  python3 sim/ekf_log.py offsets <log.BIN>... [--json <file>]      EKF3's position (XKF1) against the simulator's (SIM2)
  python3 sim/ekf_log.py glitches <log.BIN>...                     what the position estimate did in each GPS fault
  python3 sim/ekf_log.py readback <run folder> --since <epoch s>   which estimator the flight was really flown on

The sim's default flies ArduPilot on the simulator's own state (AHRS_EKF_TYPE
10): the vehicle knows exactly where it is, and a GPS fault moves nothing.
`sim/run_scenarios.sh --estimator ekf3` flies it on EKF3 (AHRS_EKF_TYPE 3), as
the aircraft does. EKF3 runs and logs in both, so any log shows how far its
position is from the truth:

  XKF1  EKF3's position, metres north, east and down of its origin, per core
  SIM2  the simulator's, metres north, east and down of where the vehicle started
  POS   the position the vehicle flies on (the simulator's under 10, EKF3's under 3)
  SIM   the simulator's, as latitude and longitude

`offsets` compares XKF1 with SIM2 on the ground, hovering and moving, and
leaves out the samples of a GPS fault (while any SIM_GPS parameter is off its
first value) and the SETTLE_S after it. `glitches` compares POS with SIM
through each fault and the SETTLE_S after it: "jumped" is a step of JUMP_M
within STEP_S, "moved slowly" the same distance without such a step, "held"
neither. `jump_after_s` counts from the fault's start and `off_for_s` is how
long the position stayed JUMP_M or more from where it had been.

`readback` finds the dataflash log a flight left (the files in SITL's log
folder written since the flight began), reads AHRS_EKF_TYPE from it and
writes <run folder>/ekf_readback.json, with the offsets and glitches of that
flight. Exit code 1 when the log does not say what scenario.json asked for.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple

SIM_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SIM_DIR.parent / "tools"))

import dataflash_params  # noqa: E402

# What AHRS_EKF_TYPE is under each estimator the sim can be flown on. "sim" is ArduPilot's SITL default, which
# the scenario builder leaves alone; "ekf3" is written into the run's sitl.parm.
AHRS_EKF_TYPE_OF = {"sim": 10, "ekf3": 3}
DEFAULT_ESTIMATOR = "sim"
READBACK_FILE = "ekf_readback.json"
SITL_LOGS = SIM_DIR / ".state" / "sitl" / "logs"

AIRBORNE_M = 1.0  # above where it stood: flying
HOVER_BELOW_MPS = 0.2  # true horizontal speed under this: hovering
MOVING_ABOVE_MPS = 1.0  # and over this: moving (between the two is neither)
SETTLE_S = 15.0  # after a GPS fault ends, EKF3 is still coming back
JUMP_M = 1.0  # the estimate moved this far from the truth: it followed the glitch
STEP_S = 1.0  # ...and within this long, it jumped
BEFORE_S = 2.0  # the estimate's error before a fault is its median over this long
METRES_PER_DEGREE = 111194.93


@dataclass
class EkfLog:
    params: Dict[str, float] = field(default_factory=dict)  # each parameter's first value
    changes: List[Tuple[float, str, float]] = field(default_factory=list)  # (s, name, new value)
    ekf: Dict[int, List[Tuple[float, float, float, float]]] = field(default_factory=dict)  # core -> (s, north, east, down)
    sim: List[Tuple[float, float, float, float, float]] = field(default_factory=list)  # (s, north, east, down, horizontal speed)
    estimate: List[Tuple[float, float, float]] = field(default_factory=list)  # POS: (s, latitude, longitude)
    truth: List[Tuple[float, float, float]] = field(default_factory=list)  # SIM: (s, latitude, longitude)
    last_s: float = 0.0


def read_log(path) -> EkfLog:
    log = EkfLog()
    last: Dict[str, float] = {}
    for name, row in dataflash_params.messages(path, ("PARM", "XKF1", "SIM2", "POS", "SIM")):
        t = float(row.get("TimeUS", 0)) * 1.0e-6
        log.last_s = max(log.last_s, t)
        if name == "PARM":
            parameter, value = dataflash_params._text(row["Name"]), float(row["Value"])
            if parameter not in log.params:
                log.params[parameter] = value
            elif last[parameter] != value:
                log.changes.append((t, parameter, value))
            last[parameter] = value
        elif name == "XKF1" and "PN" in row:
            log.ekf.setdefault(int(row.get("C", 0)), []).append((t, float(row["PN"]), float(row["PE"]), float(row["PD"])))
        elif name == "SIM2" and "PN" in row:
            log.sim.append((t, float(row["PN"]), float(row["PE"]), float(row["PD"]), math.hypot(float(row.get("VN", 0.0)), float(row.get("VE", 0.0)))))
        elif name == "POS" and "Lat" in row:
            log.estimate.append((t, row["Lat"] * 1.0e-7, row["Lng"] * 1.0e-7))
        elif name == "SIM" and "Lat" in row:
            log.truth.append((t, row["Lat"] * 1.0e-7, row["Lng"] * 1.0e-7))
    return log


def ekf_type(log: EkfLog) -> Optional[int]:
    value = log.params.get("AHRS_EKF_TYPE")
    return None if value is None else int(value)


def fault_windows(log: EkfLog) -> List[Tuple[float, float]]:
    """(start, end) of every stretch in which a SIM_GPS parameter was off its first value. One still set at the end runs to the end."""
    off: set = set()
    windows, start = [], None
    for t, name, value in log.changes:
        if not name.startswith("SIM_GPS"):
            continue
        if value != log.params[name]:
            off.add(name)
        else:
            off.discard(name)
        if off and start is None:
            start = t
        elif not off and start is not None:
            windows.append((start, t))
            start = None
    if start is not None:
        windows.append((start, log.last_s))
    return windows


def _percentile(values: List[float], fraction: float) -> float:
    ordered = sorted(values)
    rank = fraction * (len(ordered) - 1)
    low = math.floor(rank)
    high = min(low + 1, len(ordered) - 1)
    return ordered[low] + (ordered[high] - ordered[low]) * (rank - low)


def _stats(samples: List[Tuple[float, float, float]]) -> Optional[dict]:
    if not samples:
        return None
    horizontal = [math.hypot(north, east) for north, east, _ in samples]
    count = len(samples)
    return {
        "samples": count,
        "north_mean_m": sum(north for north, _, _ in samples) / count,
        "east_mean_m": sum(east for _, east, _ in samples) / count,
        "horizontal_median_m": _percentile(horizontal, 0.5),
        "horizontal_p95_m": _percentile(horizontal, 0.95),
        "horizontal_max_m": max(horizontal),
        "down_mean_m": sum(down for _, _, down in samples) / count,
        "down_max_m": max(abs(down) for _, _, down in samples),
    }


def offsets(log: EkfLog, core: int = 0) -> dict:
    """EKF3's position minus the simulator's, for one core: on the ground, hovering and moving. Metres."""
    found = {"core": core, "ground": None, "hover": None, "moving": None, "left_out_for_gps_faults": 0, "problem": ""}
    ekf = log.ekf.get(core) or []
    if not ekf or not log.sim:
        missing = [name for name, have in (("XKF1", ekf), ("SIM2", log.sim)) if not have]
        found["problem"] = "the log has no " + " and no ".join(missing)
        return found
    windows = [(start, end + SETTLE_S) for start, end in fault_windows(log)]
    ground_down = log.sim[0][3]
    kinds: Dict[str, List[Tuple[float, float, float]]] = {"ground": [], "hover": [], "moving": []}
    index, last = 0, len(log.sim) - 1
    for t, north, east, down in ekf:
        while index < last and log.sim[index + 1][0] <= t:
            index += 1
        _, true_north, true_east, true_down, speed = log.sim[index]
        if any(start <= t <= end for start, end in windows):
            found["left_out_for_gps_faults"] += 1
            continue
        airborne = ground_down - true_down > AIRBORNE_M
        if not airborne:
            kind = "ground" if speed < HOVER_BELOW_MPS else None
        elif speed < HOVER_BELOW_MPS:
            kind = "hover"
        else:
            kind = "moving" if speed >= MOVING_ABOVE_MPS else None
        if kind:
            kinds[kind].append((north - true_north, east - true_east, down - true_down))
    for kind, samples in kinds.items():
        found[kind] = _stats(samples)
    return found


def _errors(log: EkfLog) -> List[Tuple[float, float, float]]:
    """(s, north, east) of the position estimate (POS) from the truth (SIM), in metres."""
    errors = []
    index, last = 0, len(log.truth) - 1
    for t, latitude, longitude in log.estimate:
        if last < 0:
            break
        while index < last and log.truth[index + 1][0] <= t:
            index += 1
        _, true_latitude, true_longitude = log.truth[index]
        errors.append((t, (latitude - true_latitude) * METRES_PER_DEGREE, (longitude - true_longitude) * METRES_PER_DEGREE * math.cos(math.radians(true_latitude))))
    return errors


def _ekf_errors(log: EkfLog, core: int = 0) -> List[Tuple[float, float, float]]:
    """(s, north, east) of EKF3's position (XKF1) from the simulator's (SIM2), in metres."""
    errors = []
    index, last = 0, len(log.sim) - 1
    for t, north, east, _ in log.ekf.get(core) or []:
        if last < 0:
            break
        while index < last and log.sim[index + 1][0] <= t:
            index += 1
        errors.append((t, north - log.sim[index][1], east - log.sim[index][2]))
    return errors


def _through_fault(errors: List[Tuple[float, float, float]], start: float, end: float) -> dict:
    """What a position did through one fault: how far it moved from where it was, and how fast."""
    before = [(north, east) for t, north, east in errors if start - BEFORE_S <= t < start]
    during = [(t, north, east) for t, north, east in errors if start <= t <= end]
    after = [(t, north, east) for t, north, east in errors if end < t <= end + SETTLE_S]
    item = {"verdict": "no position logged", "moved_m": None, "largest_step_m": None, "jump_after_s": None, "off_for_s": None, "moved_after_m": None, "end_m": None}
    if not before or not during:
        return item
    base_north = _percentile([north for north, _ in before], 0.5)
    base_east = _percentile([east for _, east in before], 0.5)
    item["moved_m"] = max(math.hypot(north - base_north, east - base_east) for _, north, east in during)
    # A jump is looked for through the fault and the settling time after it: EKF3 gives up on a rejected fix after
    # 10 s, which for a 10 s glitch is the moment the glitch ends.
    span = during + after
    largest, jump_at, tail, off = 0.0, None, 0, 0.0
    for head in range(len(span)):
        while span[head][0] - span[tail][0] > STEP_S:
            tail += 1
        step = math.hypot(span[head][1] - span[tail][1], span[head][2] - span[tail][2])
        largest = max(largest, step)
        if jump_at is None and step >= JUMP_M:
            jump_at = span[head][0]
        if head and math.hypot(span[head][1] - base_north, span[head][2] - base_east) >= JUMP_M:
            off += span[head][0] - span[head - 1][0]
    item["largest_step_m"] = largest
    item["jump_after_s"] = None if jump_at is None else jump_at - start  # from the fault's start; later than its length: after it ended
    item["off_for_s"] = off  # how long the position was JUMP_M or more from where it had been
    if after:
        item["moved_after_m"] = max(math.hypot(north - base_north, east - base_east) for _, north, east in after)
        item["end_m"] = math.hypot(after[-1][1] - base_north, after[-1][2] - base_east)
    furthest = max(item["moved_m"], item["moved_after_m"] or 0.0)
    item["verdict"] = "jumped" if jump_at is not None else ("moved slowly" if furthest >= JUMP_M else "held")
    return item


def glitches(log: EkfLog) -> List[dict]:
    """What the position the vehicle flies on (POS) did in each GPS fault, and under "ekf3" what EKF3's own did (XKF1)."""
    estimate, ekf = _errors(log), _ekf_errors(log)
    return [{"t_start": start, "t_end": end, **_through_fault(estimate, start, end), "ekf3": _through_fault(ekf, start, end)} for start, end in fault_windows(log)]


# --- the readback after a flight -------------------------------------------------


def flight_logs(logs_dir: Path, since_s: float) -> List[Path]:
    """The dataflash logs written since `since_s` (seconds since the epoch), oldest first: the flight's own."""
    logs_dir = Path(logs_dir)
    if not logs_dir.is_dir():
        return []
    found = [(path.stat().st_mtime, path) for path in logs_dir.glob("*.BIN")]
    return [path for mtime, path in sorted(found) if mtime >= since_s]


def readback(run_dir: Path, logs_dir: Path = SITL_LOGS, since_s: float = 0.0) -> dict:
    """Which estimator the flight's own log says it flew on, against what its scenario.json asked. Written to the run folder."""
    run_dir = Path(run_dir)
    try:
        manifest = json.loads((run_dir / "scenario.json").read_text())
    except (OSError, json.JSONDecodeError):
        manifest = {}
    asked = manifest.get("estimator", DEFAULT_ESTIMATOR)
    wanted = AHRS_EKF_TYPE_OF.get(asked)
    report = {"asked": asked, "wanted_ahrs_ekf_type": wanted, "logs": [], "ahrs_ekf_type": [], "matches": None, "problem": "", "offsets": [], "glitches": []}
    problems = []
    for path in flight_logs(logs_dir, since_s):
        try:
            log = read_log(path)
        except OSError as error:
            problems.append(f"{path.name}: {error}")
            continue
        report["logs"].append(path.name)
        report["ahrs_ekf_type"].append(ekf_type(log))
        report["offsets"].append(offsets(log))
        report["glitches"].append(glitches(log))
        if ekf_type(log) != wanted:
            problems.append(f"{path.name} says AHRS_EKF_TYPE {ekf_type(log)} where estimator {asked} is {wanted}")
        changed = [f"{value:g} at {t:.1f} s" for t, name, value in log.changes if name == "AHRS_EKF_TYPE"]
        if changed:
            problems.append(f"{path.name}: AHRS_EKF_TYPE was changed in flight (to {', '.join(changed)})")
    if not report["logs"]:
        problems.append(f"the flight left no flight log in {logs_dir} (it never armed, or the log is elsewhere)")
    else:
        report["matches"] = not problems
    report["problem"] = "; ".join(problems)
    if run_dir.is_dir():
        (run_dir / READBACK_FILE).write_text(json.dumps(report, indent=2) + "\n")
    return report


def read_readback(run_dir) -> Optional[dict]:
    try:
        return json.loads((Path(run_dir) / READBACK_FILE).read_text())
    except (OSError, json.JSONDecodeError):
        return None


def summary_line(asked: str, report: Optional[dict]) -> str:
    """One line for a run's report: the estimator asked for and what the log said."""
    if report is None:
        return f"{asked} (not read back from a flight log)"
    if not report["logs"]:
        return f"{asked} ({report['problem']})"
    types = ", ".join(f"AHRS_EKF_TYPE {value} in {name}" for name, value in zip(report["logs"], report["ahrs_ekf_type"]))
    return f"{asked} ({types})" + ("" if report["matches"] else f": NOT what was asked: {report['problem']}")


# --- command line ----------------------------------------------------------------


def _cell(stats: Optional[dict], key: str) -> str:
    return "n/a" if stats is None else f"{stats[key]:.2f}"


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="EKF3 against the simulator, from dataflash logs.")
    sub = parser.add_subparsers(dest="action", required=True)
    offsets_parser = sub.add_parser("offsets")
    offsets_parser.add_argument("logs", nargs="+", type=Path)
    offsets_parser.add_argument("--json", type=Path, help="also write every log's numbers here")
    glitches_parser = sub.add_parser("glitches")
    glitches_parser.add_argument("logs", nargs="+", type=Path)
    readback_parser = sub.add_parser("readback")
    readback_parser.add_argument("run_dir", type=Path)
    readback_parser.add_argument("--logs", type=Path, default=SITL_LOGS, help="SITL's dataflash folder (default sim/.state/sitl/logs)")
    readback_parser.add_argument("--since", type=float, default=0.0, help="when the flight began, seconds since the epoch: older logs are another flight's")
    args = parser.parse_args(argv)
    if args.action == "readback":
        report = readback(args.run_dir, args.logs, args.since)
        print("estimator: " + summary_line(report["asked"], report))
        return 0 if report["matches"] else 1
    rows = []
    for path in args.logs:
        try:
            log = read_log(path)
        except OSError as error:
            print(f"{path}: {error}", file=sys.stderr)
            continue
        if args.action == "glitches":
            for item in glitches(log):
                moved = "n/a" if item["moved_m"] is None else f"{item['moved_m']:.2f} m"
                step = "n/a" if item["largest_step_m"] is None else f"{item['largest_step_m']:.2f} m"
                ekf = item["ekf3"]
                ekf_moved = "n/a" if ekf["moved_m"] is None else f"{ekf['moved_m']:.2f} m"
                when = "" if item["jump_after_s"] is None else f" {item['jump_after_s']:.1f} s after it began, off for {item['off_for_s']:.1f} s"
                print(f"{path.name}  AHRS_EKF_TYPE {ekf_type(log)}  fault {item['t_start']:.1f} to {item['t_end']:.1f} s: {item['verdict']}{when}; moved {moved} during it, largest step in {STEP_S:g} s {step}; "
                      f"EKF3's own: {ekf['verdict']}, moved {ekf_moved}")
            continue
        found = offsets(log)
        rows.append({"log": path.name, "ahrs_ekf_type": ekf_type(log), "gps_faults": len(fault_windows(log)), **found})
        cells = "  ".join(f"{kind} {_cell(found[kind], 'horizontal_median_m')}/{_cell(found[kind], 'horizontal_p95_m')}/{_cell(found[kind], 'horizontal_max_m')}" for kind in ("ground", "hover", "moving"))
        print(f"{path.name}  AHRS_EKF_TYPE {ekf_type(log)}  horizontal median/p95/max m: {cells}" + (f"  ({found['problem']})" if found["problem"] else ""))
    if args.action == "offsets" and args.json:
        args.json.write_text(json.dumps({"logs": rows}, indent=2) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
