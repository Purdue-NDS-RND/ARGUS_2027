"""The green X detector's evaluation tool (REC-1), on a handful of renders."""

import json
import sys
from pathlib import Path

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS))

import green_x_try as tool  # noqa: E402


def steady(report):
    return {key: value for key, value in report.items() if key != "ms_a_frame"}


def test_a_small_run_counts_hits_misses_and_false_alarms_and_repeats_with_its_seed():
    report = tool.evaluate(count=24, negatives=16, seed=3)
    assert report["count"] == 24 and report["hits"] <= report["found"] <= 24 and report["hits"] + len(report["misses"]) == 24
    assert report["recall"] == report["hits"] / 24 and report["recall"] >= 0.9 and report["false_alarms"] == [] and report["negatives"] == 16
    assert report["buckets"] == 12 and 0 < report["buckets_found"] <= 12 and report["false_buckets"] == 0
    assert steady(report) == steady(tool.evaluate(count=24, negatives=16, seed=3))
    assert report["ms_a_frame"]["median"] > 0.0
    lines = tool.summary(report)
    assert "recall" in lines[0] and "false alarm" in lines[0] and "bucket" in lines[2]
    json.dumps(report)


def test_the_lines_are_the_specs():
    assert tool.MIN_RECALL == 0.98 and tool.MAX_ANGLE_DEG == 3.0
    assert tool.centre_limit_px(30.0) == 2.0 and abs(tool.centre_limit_px(3.0) - 0.01 * tool.ARM_SPAN_M * 778.0 / 3.0) < 1.0e-9  # max(2 px, 1% of the span)
    assert tool.verdict({"recall": 0.985, "false_alarms": []}) and not tool.verdict({"recall": 0.97, "false_alarms": []}) and not tool.verdict({"recall": 1.0, "false_alarms": ["bullseye #4"]})
    # The X repeats every quarter turn: 3 degrees off is 3 degrees off whichever arm is measured.
    assert abs(tool.angle_error_deg(0.0, 45.0)) < 1.0e-9 and abs(tool.angle_error_deg(0.0, 135.0)) < 1.0e-9 and abs(tool.angle_error_deg(0.05, 45.0) - 2.8648) < 1.0e-3


def test_the_command_line_writes_its_report(tmp_path, capsys):
    out = tmp_path / "report.json"
    code = tool.main(["--n", "10", "--negatives", "8", "--seed", "2", "--report", str(out)])
    report = json.loads(out.read_text())
    assert code == (0 if tool.verdict(report) else 1) and report["count"] == 10 and ("PASS" in capsys.readouterr().out) == tool.verdict(report)


def test_the_arm_sweep_counts_the_x_and_the_bucket_for_each_arm_width_and_height():
    report = tool.arm_sweep(arms_m=(0.5,), heights_m=(1.5, 8.0), per_cell=6, seed=2)
    near, far = report["cells"]
    assert (near["arm_width_m"], near["height_m"], far["arm_width_m"], far["height_m"]) == (0.5, 1.5, 0.5, 8.0)
    for cell in (near, far):
        assert cell["renders"] == 6 and cell["bare"] == 3
        assert 0 <= cell["x_hits"] <= cell["x_found"] <= 6 and 0 <= cell["bucket_hits"] <= cell["bucket_found"] <= 6 and 0 <= cell["false_buckets"] <= 3
    # The detector as built, on the mat it was built for: the X and the bucket from 8 m, the bucket alone from 1.5 m.
    assert far["x_hits"] >= 5 and far["bucket_hits"] >= 5 and far["false_buckets"] == 0
    assert near["x_found"] == 0 and near["bucket_hits"] >= 5 and near["false_buckets"] == 0
    assert report == tool.arm_sweep(arms_m=(0.5,), heights_m=(1.5, 8.0), per_cell=6, seed=2)
    json.dumps(report)
    # The same pictures for every arm width but for the arms: the widths are compared on like renders.
    two = tool.arm_sweep(arms_m=(0.3, 0.5), heights_m=(8.0,), per_cell=6, seed=2)
    assert [cell["arm_width_m"] for cell in two["cells"]] == [0.3, 0.5] and two["cells"][1] == far
    table = tool.arm_sweep_table(two)
    assert table[0].startswith("| Height (m) | 0.3 m arms: X | 0.3 m arms: bucket | 0.5 m arms: X | 0.5 m arms: bucket |") and len(table) == 3
    assert table[2].startswith("| 8 | ") and f"{far['x_hits']}/6" in table[2] and f"{far['bucket_hits']}/6" in table[2]


def test_the_bucket_counts_as_found_within_a_quarter_of_its_width_or_two_pixels():
    assert tool.bucket_limit_px(25.0) == 2.0 and abs(tool.bucket_limit_px(1.0) - 0.25 * 0.2 * 778.0) < 1.0e-9


def test_the_command_line_runs_the_arm_sweep(tmp_path, capsys):
    out = tmp_path / "sweep.json"
    code = tool.main(["--arm-sweep", "--arms", "0.5", "--heights", "8", "--per-cell", "4", "--seed", "2", "--report", str(out)])
    report = json.loads(out.read_text())
    assert code == 0 and len(report["cells"]) == 1 and "| Height (m) |" in capsys.readouterr().out


def test_the_specs_run_can_be_made_on_narrow_arms_and_with_the_arms_width_given():
    """Arms a tenth of a metre wide, as in the rules' example X, each picture by itself and then as on the way down."""
    report = tool.evaluate(count=16, negatives=8, seed=3, arm_width_m=0.1, max_height_m=20.0)
    assert (report["arm_width_m"], report["known_arm"], report["max_height_m"]) == (0.1, False, 20.0)
    assert report["recall"] >= 0.9 and report["false_alarms"] == [] and report["false_buckets"] == 0 and report["buckets_found"] >= 6
    known = tool.evaluate(count=16, negatives=8, seed=3, arm_width_m=0.1, known_arm=True, max_height_m=20.0)
    assert known["known_arm"] and known["recall"] >= 0.9 and known["false_alarms"] == [] and known["false_buckets"] == 0
    # The spec's own run is the 0.5 m mat from 3 to 30 m, each picture by itself.
    plain = tool.evaluate(count=4, negatives=4, seed=3)
    assert (plain["arm_width_m"], plain["known_arm"], plain["max_height_m"]) == (0.5, False, 30.0)


def test_the_arm_sweep_with_the_arms_width_given_finds_the_bucket_from_close_by_on_narrow_arms():
    alone = tool.arm_sweep(arms_m=(0.1,), heights_m=(1.0, 10.0), per_cell=6, seed=2)
    known = tool.arm_sweep(arms_m=(0.1,), heights_m=(1.0, 10.0), per_cell=6, seed=2, known_arm=True)
    assert not alone["known_arm"] and known["known_arm"]
    # From 10 m the whole X is in the picture and says how wide its arms are; from 1 m no picture can, and the bucket is held to nothing it can be sure of.
    assert alone["cells"][1]["x_hits"] >= 5 and alone["cells"][1]["bucket_hits"] >= 5 and alone["cells"][0]["bucket_hits"] == 0
    assert known["cells"][1]["bucket_hits"] >= 5 and known["cells"][0]["bucket_hits"] >= 5
    assert all(cell["false_buckets"] == 0 for cell in alone["cells"] + known["cells"])
