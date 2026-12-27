"""The home marker read offline in saved frames, as saved and with the axis bars painted out (sim/marker_frames.py). No ROS, no Gazebo."""

import json
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

SIM = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM))

import frame_saver  # noqa: E402
import marker_frames  # noqa: E402
from drone_target_cv import home_marker  # noqa: E402

pytestmark = pytest.mark.skipif(not home_marker.available(), reason="this OpenCV has no aruco module with the AprilTag 36h11 dictionary")

BLUE, ORANGE = (255, 0, 0), (20, 110, 235)  # BGR: the standing bar's colour, and the bucket's


def scene(bar_to=None, bar_px: int = 2) -> np.ndarray:
    """A 640 x 360 picture of grey ground with the tag (64 px across its border) right of the middle, and a bar from the tag's centre."""
    picture = np.full((360, 640, 3), 120, dtype=np.uint8)
    tag = home_marker.picture(0, cell_px=8)
    side = tag.shape[0]
    picture[180 - side // 2 : 180 + side // 2, 400 - side // 2 : 400 + side // 2] = tag[:, :, None]
    if bar_to is not None:
        cv2.line(picture, (400, 180), bar_to, BLUE, bar_px, cv2.LINE_AA)
    return picture


def test_a_bar_two_pixels_wide_from_the_tags_centre_stops_the_read_and_painting_it_out_brings_it_back():
    clean = marker_frames.read_frame(scene())
    assert clean["read_as_saved"] and clean["read_painted_out"] and clean["bar_px"] == 0 and clean["side_px"] == pytest.approx(64.0, abs=1.0)
    for bar_to in ((639, 180), (639, 300), (400, 359)):
        barred = marker_frames.read_frame(scene(bar_to))
        assert barred["read_painted_out"] and barred["bar_px"] > 300
        if bar_to != (639, 300):  # across the border at a slant: OpenCV 4.6 does not read it, 5.0 does
            assert not barred["read_as_saved"]
        assert (barred["u"], barred["v"]) == pytest.approx((399.5, 179.5), abs=1.5)


def test_only_the_bars_colours_are_painted_out():
    picture = scene()
    cv2.circle(picture, (150, 180), 60, ORANGE, -1)  # the bucket under the camera
    assert not marker_frames.bar_mask(picture).any()
    painted, pixels = marker_frames.paint_out(picture)
    assert pixels == 0 and np.array_equal(painted, picture)
    for colour in ((0, 0, 255), (0, 255, 0), BLUE):
        barred = picture.copy()
        cv2.line(barred, (10, 20), (300, 20), colour, 2)
        mask = marker_frames.bar_mask(barred)
        assert mask[20, 100] == 255 and mask[180, 150] == 0 and mask[180, 400] == 0
        painted, pixels = marker_frames.paint_out(barred)
        assert pixels > 500 and np.abs(painted[20, 100].astype(int) - 120).max() <= 2  # the ground's grey is back
    assert marker_frames.bar_mask(barred, bars=("red",))[20, 100] == 0  # asked for one bar only: the blue one stays


def test_the_true_pose_of_a_frames_moment_is_the_nearest_in_the_trace():
    lines = [json.dumps({"t": t, "pose": "vehicle", "e": t, "n": 0.0, "u": 5.0}) for t in (10.0, 10.1, 10.2)] + [json.dumps({"t": 10.1, "pose": "bucket", "e": 0, "n": 0, "u": 0}), ""]
    truth = marker_frames.Truth(lines)
    assert truth.at(10.04) == (10.0, 0.0, 5.0) and truth.at(10.16) == (10.2, 0.0, 5.0) and truth.at(12.0) is None and marker_frames.Truth([]).at(1.0) is None


def test_a_run_folders_frames_are_read_oldest_first_and_counted_by_part(tmp_path, capsys):
    frames = tmp_path / "frames"
    frames.mkdir()
    pictures = {100.0: scene(), 110.0: scene((639, 180)), 110.5: scene((400, 359)), 111.0: np.full((360, 640, 3), 120, dtype=np.uint8)}
    for t_s, picture in pictures.items():
        assert cv2.imwrite(str(frames / frame_saver.frame_name(t_s)), picture)
    (tmp_path / "frames.json").write_text(json.dumps({"start_s": 110.0, "seconds": 5.0}))
    (tmp_path / "trace.jsonl").write_text(json.dumps({"t": 110.02, "pose": "vehicle", "e": 3.0, "n": 4.0, "u": 5.19}) + "\n")
    rows = marker_frames.read_folder(tmp_path)
    assert [row["t_s"] for row in rows] == [100.0, 110.0, 110.5, 111.0] and [row["part"] for row in rows] == ["elsewhere", "stretch", "stretch", "stretch"]
    assert (rows[1]["height_m"], rows[1]["from_takeoff_m"], rows[0]["height_m"]) == (5.19, 5.0, None)
    assert marker_frames.summary(rows) == [
        {"part": "stretch", "frames": 3, "with_bar_pixels": 2, "read_as_saved": 0, "read_painted_out": 2},
        {"part": "elsewhere", "frames": 1, "with_bar_pixels": 0, "read_as_saved": 1, "read_painted_out": 1},
    ]
    out = tmp_path / "rows.csv"
    assert marker_frames.main([str(tmp_path), "--csv", str(out)]) == 0
    assert "| stretch | 3 | 2 | 0 | 2 |" in capsys.readouterr().out and out.read_text().splitlines()[0].startswith("frame,t_s,part,read_as_saved")
    assert marker_frames.main([str(tmp_path / "nowhere")]) == 2
