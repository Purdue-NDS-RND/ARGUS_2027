#!/usr/bin/env python3
"""The home marker looked for in saved camera frames, as saved and with the world's axis bars painted out (a diagnostic).

  python3 sim/marker_frames.py <run folder> [--csv <file>] [--tag <id>]

Reads the pictures sim/frame_saver.py left in <run folder>/frames and runs
the detector node's own `home_marker.find` on each, twice: on the picture as
the camera gave it, and on a copy in which the pixels of the base world's
three axis bars (pure red, green and blue: nothing else on the field is)
are painted over from what lies beside them. It prints how many frames the
tag was read in each way, for the saved stretch and for the frames outside
it, and with --csv writes one row a frame, with the vehicle's true height
and distance from the takeoff point when the run's trace.jsonl has them.

No ROS, no Gazebo: it runs on the laptop after the flight.
"""

from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
import sys
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "src" / "drone_target_cv"))

from drone_target_cv import home_marker  # noqa: E402  (no ROS imports: used from the source tree)

# The bars are pure red, green and blue (sim/worlds/argus_runway.sdf, model "axes"). OpenCV's hue runs 0 to 180:
# red 0, green 60, blue 120. The bucket's orange is hue 12 and is left alone.
BAR_HUES = {"red": 0, "green": 60, "blue": 120}
HUE_TOLERANCE = 5
MIN_SATURATION = 90  # of 255: a bar a pixel wide on white or grey ground is a pale tint of its colour
MIN_VALUE = 25  # darker than this has no hue to speak of
GROW_PX = 1  # the mask is grown by this before painting: the bar's edge pixels are a blend
INPAINT_RADIUS_PX = 3


def bar_mask(bgr: np.ndarray, bars: Sequence[str] = tuple(BAR_HUES)) -> np.ndarray:
    """Where the picture has the colour of an axis bar: a uint8 mask, 255 on the bars."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    hue, saturation, value = (hsv[:, :, index].astype(np.int16) for index in range(3))
    coloured = (saturation >= MIN_SATURATION) & (value >= MIN_VALUE)
    mask = np.zeros(hue.shape, dtype=bool)
    for name in bars:
        away = np.abs(hue - BAR_HUES[name])
        mask |= np.minimum(away, 180 - away) <= HUE_TOLERANCE
    return ((mask & coloured) * 255).astype(np.uint8)


def paint_out(bgr: np.ndarray, bars: Sequence[str] = tuple(BAR_HUES)) -> Tuple[np.ndarray, int]:
    """The picture with the bars' pixels painted over from their surroundings, and how many pixels the bars had."""
    mask = bar_mask(bgr, bars)
    pixels = int(np.count_nonzero(mask))
    if not pixels:
        return bgr.copy(), 0
    grown = cv2.dilate(mask, np.ones((2 * GROW_PX + 1, 2 * GROW_PX + 1), dtype=np.uint8))
    return cv2.inpaint(bgr, grown, INPAINT_RADIUS_PX, cv2.INPAINT_TELEA), pixels


class Truth:
    """The vehicle's true pose at a moment, from the run's trace.jsonl (sim time, as the frames' stamps are)."""

    def __init__(self, lines: Sequence[str]) -> None:
        self._t: List[float] = []
        self._pose: List[Tuple[float, float, float]] = []
        for line in lines:
            row = json.loads(line) if line.strip() else {}
            if row.get("pose") == "vehicle":
                self._t.append(float(row["t"]))
                self._pose.append((float(row["e"]), float(row["n"]), float(row["u"])))

    def at(self, t_s: float, within_s: float = 0.5) -> Optional[Tuple[float, float, float]]:
        """(east, north, up) of the vehicle nearest in time to `t_s`, or None with no pose within `within_s` of it."""
        if not self._t:
            return None
        index = bisect.bisect_left(self._t, t_s)
        best = min((i for i in (index - 1, index) if 0 <= i < len(self._t)), key=lambda i: abs(self._t[i] - t_s))
        return self._pose[best] if abs(self._t[best] - t_s) <= within_s else None


def read_frame(bgr: np.ndarray, tag_id: int = home_marker.DEFAULT_ID) -> dict:
    """What `home_marker.find` makes of one picture, as saved and with the bars painted out."""
    saved = home_marker.find(bgr, tag_id)
    painted, bar_px = paint_out(bgr)
    cleared = home_marker.find(painted, tag_id)
    seen = cleared or saved
    return {
        "read_as_saved": saved is not None,
        "read_painted_out": cleared is not None,
        "bar_px": bar_px,
        "u": None if seen is None else round(seen.u, 1),
        "v": None if seen is None else round(seen.v, 1),
        "side_px": None if seen is None else round(seen.side_px, 1),
    }


def read_folder(run_dir: Path, tag_id: int = home_marker.DEFAULT_ID) -> List[dict]:
    """One row a saved frame, oldest first."""
    report_file, trace_file = run_dir / "frames.json", run_dir / "trace.jsonl"
    report = json.loads(report_file.read_text()) if report_file.is_file() else {}
    truth = Truth(trace_file.read_text().splitlines() if trace_file.is_file() else [])
    start = report.get("start_s")
    rows = []
    for path in sorted((run_dir / "frames").glob("*.png")):
        picture = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if picture is None:
            continue
        t_s = float(path.stem)
        pose = truth.at(t_s)
        in_stretch = start is not None and start <= t_s < start + float(report.get("seconds", 0.0))
        row = {"frame": path.name, "t_s": t_s, "part": "stretch" if in_stretch else "elsewhere", **read_frame(picture, tag_id)}
        row["height_m"] = None if pose is None else round(pose[2], 2)
        row["from_takeoff_m"] = None if pose is None else round(math.hypot(pose[0], pose[1]), 2)
        rows.append(row)
    return rows


def summary(rows: Sequence[dict]) -> List[dict]:
    """Frames and reads for each part of the flight the frames come from."""
    out = []
    for part in ("stretch", "elsewhere"):
        mine = [row for row in rows if row["part"] == part]
        out.append(
            {
                "part": part,
                "frames": len(mine),
                "with_bar_pixels": sum(1 for row in mine if row["bar_px"]),
                "read_as_saved": sum(1 for row in mine if row["read_as_saved"]),
                "read_painted_out": sum(1 for row in mine if row["read_painted_out"]),
            }
        )
    return out


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="The home marker in a run's saved frames, as saved and with the axis bars painted out.")
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--csv", type=Path, help="write one row a frame here")
    parser.add_argument("--tag", type=int, default=home_marker.DEFAULT_ID)
    args = parser.parse_args(argv)
    if not (args.run_dir / "frames").is_dir():
        print(f"ERROR: {args.run_dir} has no frames folder (the scenario needs save_frames)", file=sys.stderr)
        return 2
    rows = read_folder(args.run_dir, args.tag)
    if args.csv is not None:
        with open(args.csv, "w", newline="") as out:
            writer = csv.DictWriter(out, fieldnames=list(rows[0]) if rows else ["frame"])
            writer.writeheader()
            writer.writerows(rows)
    print("| Frames | Count | With bar pixels | Tag read as saved | Tag read with the bars painted out |")
    print("| --- | --- | --- | --- | --- |")
    for line in summary(rows):
        print(f"| {line['part']} | {line['frames']} | {line['with_bar_pixels']} | {line['read_as_saved']} | {line['read_painted_out']} |")
    return 0 if rows else 1


if __name__ == "__main__":
    sys.exit(main())
