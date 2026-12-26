#!/usr/bin/env python3
"""The green X and bucket detector (REC-1) on synthetic renders: the spec's pass lines. No ROS.

  python3 tools/green_x_try.py --n 300 --negatives 200 --seed 1

Positives: the X mat as the downward camera (1280 x 720, focal length 778 px)
sees it from 3 to 30 m, at any rotation, off centre, tilted up to 8 degrees
each way, blurred, noisy, darker and brighter, on a noisy green field, with a
bucket on every second one. A hit is the X found with its centre within
max(2 px, 1% of the X's span) and its angle within 3 degrees.

Negatives: bullseyes, numbered markers (last year's and this year's) and
bare green-noise fields. Any X reported on one is a false alarm.

The spec's lines: recall at least 98%, no false alarm. Exit code 0 when both
are met, 1 otherwise.

  python3 tools/green_x_try.py --arm-sweep --per-cell 40 --seed 1

The arm sweep: the same renders with arms of each width (0.1, 0.2, 0.3 and
0.5 m by default) from each height (1 to 25 m), a bucket on every one, and
half as many again with no bucket. For each width and height it counts the
X found within the spec's centre and angle lines, the bucket found within
max(2 px, a quarter of its width) of where it is, and a bucket reported on
a mat that had none. It measures and has no pass line: exit code 0.
Each picture is looked at by itself, as the first of a flight would be. With
--known-arm the detector is given the arm's width with each picture, as it
has it on the way down once it has seen the whole X from above
(green_x.ArmRuler).
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path
from typing import List, Optional

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))
for package in ("drone_target_cv", "drone_mission_core"):
    sys.path.insert(0, str(REPO / "src" / package))

FOCAL_PX = 778.0
SIZE = (1280, 720)
ARM_SPAN_M = 2.0 * (2.5 * math.sqrt(2.0) - 0.25)
MIN_RECALL = 0.98
MAX_ANGLE_DEG = 3.0
SWEEP_ARMS_M = (0.1, 0.2, 0.3, 0.5)
SWEEP_HEIGHTS_M = (1.0, 1.5, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 15.0, 20.0, 25.0)
BUCKET_M = 0.2


def centre_limit_px(height_m: float) -> float:
    return max(2.0, 0.01 * ARM_SPAN_M * FOCAL_PX / height_m)


def angle_error_deg(found_rad: float, rotation_deg: float) -> float:
    """The arms are on the mat's diagonals, 45 degrees from the picture's axes at zero rotation; the period is 90."""
    true = (45.0 - rotation_deg) % 90.0
    return abs((math.degrees(found_rad) - true + 45.0) % 90.0 - 45.0)


def evaluate(count: int = 300, negatives: int = 200, seed: int = 1, arm_width_m: float = 0.5, known_arm: bool = False, max_height_m: float = 30.0) -> dict:
    """The spec's run. `arm_width_m` draws the mats with arms that wide; `known_arm` gives the detector that width with
    every picture, the negatives too, as it has it on the way down (green_x.ArmRuler); the mats are seen from 3 m to `max_height_m`."""
    import numpy as np
    import synth_targets

    from drone_target_cv import green_x

    rng = np.random.default_rng(seed)
    hits = found_count = buckets = buckets_found = false_buckets = 0
    worst_centre = worst_angle = 0.0
    misses: List[dict] = []
    took_ms = []
    for index in range(count):
        height_m = float(rng.uniform(3.0, max_height_m))
        rotation = float(rng.uniform(0.0, 360.0))
        reach = 0.25 * SIZE[1]
        bucket = bool(index % 2)
        options = synth_targets.RenderOptions(
            width=SIZE[0], height=SIZE[1], mpp=height_m / FOCAL_PX, rotation_deg=rotation,
            offset_px=(float(rng.uniform(-reach, reach)), float(rng.uniform(-reach, reach))),
            tilt_deg=(float(rng.uniform(-8.0, 8.0)), float(rng.uniform(-8.0, 8.0))),
            blur_sigma_px=float(rng.uniform(0.0, 1.0)), noise_sigma=float(rng.uniform(0.0, 4.0)), brightness=float(rng.uniform(0.8, 1.15)),
            background="noise", supersample=2,
        )  # fmt: skip
        image, truth = synth_targets.render(synth_targets.XMat(shape="circle" if index % 5 == 0 else "square", arm_width_m=arm_width_m, bucket=bucket), options, seed=seed * 100003 + index)
        started = time.perf_counter()
        result = green_x.detect(image, arm_width_m=arm_width_m) if known_arm else green_x.detect(image)
        took_ms.append((time.perf_counter() - started) * 1000.0)
        buckets += bucket
        buckets_found += bucket and result.bucket is not None
        false_buckets += (not bucket) and result.bucket is not None
        if result.x is None:
            misses.append({"index": index, "height_m": round(height_m, 1), "why": "not found"})
            continue
        found_count += 1
        centre = math.hypot(result.x.cx - truth["center_px"][0], result.x.cy - truth["center_px"][1])
        angle = angle_error_deg(result.x.angle_rad, rotation)
        if centre <= centre_limit_px(height_m) and angle <= MAX_ANGLE_DEG:
            hits += 1
            worst_centre, worst_angle = max(worst_centre, centre / centre_limit_px(height_m)), max(worst_angle, angle)
        else:
            misses.append({"index": index, "height_m": round(height_m, 1), "why": f"centre {centre:.1f} px (limit {centre_limit_px(height_m):.1f}), angle {angle:.1f} deg"})
    false_alarms: List[str] = []
    kinds = ("bullseye", "marker", "marker27", "green noise")
    for index in range(negatives):
        kind = kinds[index % len(kinds)]
        options = synth_targets.RenderOptions(
            width=SIZE[0], height=SIZE[1], mpp=float(rng.uniform(3.0, 30.0)) / FOCAL_PX, rotation_deg=float(rng.uniform(0.0, 360.0)),
            blur_sigma_px=float(rng.uniform(0.0, 1.0)), noise_sigma=float(rng.uniform(0.0, 4.0)), brightness=float(rng.uniform(0.8, 1.15)),
            background="noise", background_color=(int(rng.integers(40, 110)), int(rng.integers(110, 190)), int(rng.integers(40, 110))), supersample=2,
        )  # fmt: skip
        if kind == "green noise":
            image = synth_targets._background(options, np.random.default_rng(seed * 7919 + index))
            image = np.clip(image, 0, 255).astype(np.uint8)
        else:
            target = {"bullseye": synth_targets.Bullseye(), "marker": synth_targets.NumberedMarker(digit=index % 10), "marker27": synth_targets.SurveyMarker(digit=index % 10)}[kind]
            if kind != "bullseye":
                options = synth_targets.RenderOptions(**{**options.__dict__, "mpp": float(rng.uniform(0.002, 0.02))})
            image, _truth = synth_targets.render(target, options, seed=seed * 7919 + index)
        seen = green_x.detect(image, arm_width_m=arm_width_m) if known_arm else green_x.detect(image)
        if seen.x is not None or seen.bucket is not None:  # a bucket by itself (the near field) on a picture with no mat is a false alarm too
            false_alarms.append(f"{kind} #{index}" + ("" if seen.x is not None else " (a bucket with no X)"))
    return {
        "count": count,
        "found": found_count,
        "hits": hits,
        "recall": hits / count if count else 0.0,
        "worst_centre_share_of_limit": round(worst_centre, 3),
        "worst_angle_deg": round(worst_angle, 2),
        "misses": misses,
        "buckets": buckets,
        "buckets_found": buckets_found,
        "false_buckets": false_buckets,  # a bucket reported on a mat that had none
        "negatives": negatives,
        "false_alarms": false_alarms,
        "ms_a_frame": {"median": round(float(np.median(took_ms)), 2), "p95": round(float(np.percentile(took_ms, 95)), 2)} if took_ms else None,
        "seed": seed,
        "arm_width_m": arm_width_m,
        "known_arm": known_arm,
        "max_height_m": max_height_m,
    }


def bucket_limit_px(height_m: float) -> float:
    return max(2.0, 0.25 * BUCKET_M * FOCAL_PX / height_m)


def arm_sweep(arms_m=SWEEP_ARMS_M, heights_m=SWEEP_HEIGHTS_M, per_cell: int = 40, seed: int = 1, known_arm: bool = False) -> dict:
    """The X and the bucket counted for each arm width at each height, on the same renders but for the arms.

    `known_arm`: the detector is told the arm's width with each picture, as it knows it once it has seen the whole X.
    """
    import numpy as np
    import synth_targets

    from drone_target_cv import green_x

    cells = []
    for arm in arms_m:
        for height_index, height_m in enumerate(heights_m):
            # The draws depend on the seed and the height only: every arm width gets the same pictures.
            rng = np.random.default_rng([seed, height_index])
            cell = {"arm_width_m": float(arm), "height_m": float(height_m), "renders": per_cell, "bare": per_cell // 2, "x_found": 0, "x_hits": 0, "bucket_found": 0, "bucket_hits": 0, "false_buckets": 0}
            for index in range(per_cell + per_cell // 2):
                bucket = index < per_cell
                rotation = float(rng.uniform(0.0, 360.0))
                reach = 0.25 * SIZE[1]
                options = synth_targets.RenderOptions(
                    width=SIZE[0], height=SIZE[1], mpp=height_m / FOCAL_PX, rotation_deg=rotation,
                    offset_px=(float(rng.uniform(-reach, reach)), float(rng.uniform(-reach, reach))),
                    tilt_deg=(float(rng.uniform(-8.0, 8.0)), float(rng.uniform(-8.0, 8.0))),
                    blur_sigma_px=float(rng.uniform(0.0, 1.0)), noise_sigma=float(rng.uniform(0.0, 4.0)), brightness=float(rng.uniform(0.8, 1.15)),
                    background="noise", supersample=2,
                )  # fmt: skip
                mat = synth_targets.XMat(shape="circle" if index % 5 == 0 else "square", arm_width_m=float(arm), bucket=bucket)
                image, truth = synth_targets.render(mat, options, seed=seed * 100003 + 1000 * height_index + index)
                result = green_x.detect(image, arm_width_m=float(arm)) if known_arm else green_x.detect(image)
                if not bucket:
                    cell["false_buckets"] += result.bucket is not None
                    continue
                if result.x is not None:
                    cell["x_found"] += 1
                    centre = math.hypot(result.x.cx - truth["center_px"][0], result.x.cy - truth["center_px"][1])
                    cell["x_hits"] += centre <= centre_limit_px(height_m) and angle_error_deg(result.x.angle_rad, rotation) <= MAX_ANGLE_DEG
                if result.bucket is not None:
                    cell["bucket_found"] += 1
                    cell["bucket_hits"] += math.hypot(result.bucket.cx - truth["center_px"][0], result.bucket.cy - truth["center_px"][1]) <= bucket_limit_px(height_m)
            cells.append({key: (int(value) if isinstance(value, (bool, np.integer)) else value) for key, value in cell.items()})
    return {"cells": cells, "per_cell": per_cell, "seed": seed, "size": list(SIZE), "focal_px": FOCAL_PX, "known_arm": known_arm}


def arm_sweep_table(report: dict) -> List[str]:
    """The sweep as a table in Markdown: a row a height, and for each arm width the X's hits and the bucket's (with any false bucket)."""
    arms = sorted({cell["arm_width_m"] for cell in report["cells"]})
    heights = sorted({cell["height_m"] for cell in report["cells"]})
    by = {(cell["arm_width_m"], cell["height_m"]): cell for cell in report["cells"]}
    lines = ["| Height (m) | " + " | ".join(f"{arm:g} m arms: X | {arm:g} m arms: bucket" for arm in arms) + " |", "| --- |" + " --- | --- |" * len(arms)]
    for height_m in heights:
        row = [f"{height_m:g}"]
        for arm in arms:
            cell = by[(arm, height_m)]
            row.append(f"{cell['x_hits']}/{cell['renders']}")
            row.append(f"{cell['bucket_hits']}/{cell['renders']}" + (f" ({cell['false_buckets']} false of {cell['bare']})" if cell["false_buckets"] else ""))
        lines.append("| " + " | ".join(row) + " |")
    return lines


def verdict(report: dict) -> bool:
    """The spec's two lines. (A bucket reported where there is none is counted and shown; the spec has no line for it.)"""
    return report["recall"] >= MIN_RECALL and not report["false_alarms"]


def summary(report: dict) -> List[str]:
    lines = [
        f"{'PASS' if verdict(report) else 'FAIL'}: recall {100.0 * report['recall']:.1f}% ({report['hits']} of {report['count']} within the centre and angle lines; {report['found']} found at all), "
        f"{len(report['false_alarms'])} false alarm(s) on {report['negatives']} bullseye, marker and green-noise renders; lines {100 * MIN_RECALL:.0f}% and none",
        f"worst hit: centre at {100.0 * report['worst_centre_share_of_limit']:.0f}% of its limit, angle {report['worst_angle_deg']:g} deg (limit {MAX_ANGLE_DEG:g}); seed {report['seed']}",
        f"bucket: found on {report['buckets_found']} of the {report['buckets']} mats that had one, and on {report['false_buckets']} of the {report['count'] - report['buckets']} that had none",
    ]
    if report["misses"]:
        lines.append("misses: " + "; ".join(f"#{miss['index']} at {miss['height_m']} m: {miss['why']}" for miss in report["misses"][:8]))
    if report["false_alarms"]:
        lines.append("false alarms: " + ", ".join(report["false_alarms"][:8]))
    if report["ms_a_frame"]:
        lines.append(f"time a frame: median {report['ms_a_frame']['median']:g} ms, 95th percentile {report['ms_a_frame']['p95']:g} ms (this machine, 1280 x 720)")
    return lines


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Recall and false alarms of the green X detector on synthetic renders.")
    parser.add_argument("--n", type=int, default=300, help="X mats to render")
    parser.add_argument("--negatives", type=int, default=200, help="bullseyes, markers and green-noise fields to render")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--report", type=Path, help="also write the numbers here as JSON")
    parser.add_argument("--arm-width", type=float, default=0.5, help="the arms' width in metres on the mats rendered (the spec's run is on 0.5)")
    parser.add_argument("--max-height", type=float, default=30.0, help="the mats are seen from 3 m to this height")
    parser.add_argument("--arm-sweep", action="store_true", help="count the X and the bucket for each arm width at each height instead")
    parser.add_argument("--arms", default=",".join(f"{arm:g}" for arm in SWEEP_ARMS_M), help="arm widths in metres, for --arm-sweep")
    parser.add_argument("--heights", default=",".join(f"{height:g}" for height in SWEEP_HEIGHTS_M), help="heights in metres, for --arm-sweep")
    parser.add_argument("--per-cell", type=int, default=40, help="renders with a bucket for each width and height, for --arm-sweep")
    parser.add_argument("--known-arm", action="store_true", help="give the detector the arm's width with each picture, as it has it on the way down")
    args = parser.parse_args(argv)
    if args.arm_sweep:
        report = arm_sweep(tuple(float(arm) for arm in args.arms.split(",")), tuple(float(height) for height in args.heights.split(",")), args.per_cell, args.seed, args.known_arm)
        for line in arm_sweep_table(report):
            print(line)
        if args.report is not None:
            args.report.write_text(json.dumps(report, indent=2) + "\n")
        return 0
    report = evaluate(args.n, args.negatives, args.seed, args.arm_width, args.known_arm, args.max_height)
    for line in summary(report):
        print(line)
    if args.report is not None:
        args.report.write_text(json.dumps(report, indent=2) + "\n")
    return 0 if verdict(report) else 1


if __name__ == "__main__":
    sys.exit(main())
