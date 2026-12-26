"""The green X and bucket detector on arms of any width from 0.1 to 0.5 m (REC-1): tools/synth_targets.py draws the mats.

The rules' example X has arms about 2% of the mat's width, 0.1 m on a 5 m mat; the detector was built on 0.5 m.
"""

import math
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

SRC = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(SRC / "drone_target_cv"), str(SRC / "drone_mission_core"), str(SRC.parent / "tools")]

import synth_targets  # noqa: E402
from drone_target_cv import green_x as gx  # noqa: E402

FOCAL_PX = 778.0  # the downward camera's focal length at 1280 px wide (the spec's number)
SIM_SIZE, SIM_FOCAL_PX = (640, 360), 389.0  # the sim's downward camera
ARM_SPAN_M = 2.0 * (2.5 * math.sqrt(2.0) - 0.25)  # arm tip to arm tip of the 5 m mat
ARMS_M = (0.1, 0.2, 0.3, 0.5)
ORANGE = (20, 110, 235)


def x_mat(arm_m, height_m, bucket=True, rotation_deg=20.0, offset=(30.0, -20.0), seed=1, shape="square", **more):
    """The X mat with arms `arm_m` wide as the downward camera sees it from `height_m`, and its truth."""
    options = synth_targets.RenderOptions(width=1280, height=720, mpp=height_m / FOCAL_PX, rotation_deg=rotation_deg, offset_px=offset, background="noise", supersample=2, **more)
    return synth_targets.render(synth_targets.XMat(arm_width_m=arm_m, bucket=bucket, shape=shape), options, seed=seed)


def sim_mat(arm_m, height_m, bucket=True, offset=(0.0, 0.0), rotation_deg=20.0, **more):
    options = synth_targets.RenderOptions(width=SIM_SIZE[0], height=SIM_SIZE[1], mpp=height_m / SIM_FOCAL_PX, rotation_deg=rotation_deg, offset_px=offset, background="noise", supersample=2, **more)
    return synth_targets.render(synth_targets.XMat(arm_width_m=arm_m, bucket=bucket), options, seed=2)


def off_by(found, truth):
    return math.hypot(found.cx - truth["center_px"][0], found.cy - truth["center_px"][1])


def angle_error_deg(found_rad, rotation_deg):
    true = (45.0 - rotation_deg) % 90.0
    return abs((math.degrees(found_rad) - true + 45.0) % 90.0 - 45.0)


@pytest.mark.parametrize("arm_m", ARMS_M)
@pytest.mark.parametrize("height_m", [8.0, 10.0, 15.0, 20.0, 25.0])
def test_the_whole_x_is_found_and_measured_whatever_its_arms_width(arm_m, height_m):
    image, truth = x_mat(arm_m, height_m)
    found = gx.detect(image).x
    assert found is not None, "no X"
    assert off_by(found, truth) <= max(2.0, 0.01 * ARM_SPAN_M * FOCAL_PX / height_m) and angle_error_deg(found.angle_rad, 20.0) <= 3.0
    # The X's own size and the arm's width in metres, read off the X: its width against its length.
    # (From 25 m a 0.1 m arm is a pixel and a half wide in the shrunk picture, and reads up to a third wide; and the
    # 0.25 m of mat past a tip, by which a tip is known, is under four pixels: the X may then not pass for whole.)
    assert found.arm_width_m == pytest.approx(arm_m, rel=0.25 if height_m < 20.0 else 0.35) and (found.whole or height_m >= 25.0)
    assert found.span_px == pytest.approx(ARM_SPAN_M * FOCAL_PX / height_m, rel=0.15)
    assert found.arm_width_px == pytest.approx(arm_m * FOCAL_PX / height_m, rel=0.25, abs=1.5)


@pytest.mark.parametrize("arm_m", ARMS_M)
@pytest.mark.parametrize("height_m", [4.0, 6.0, 8.0, 10.0, 15.0])
def test_the_bucket_is_found_on_the_crossing_whatever_the_arms_width(arm_m, height_m):
    """On 0.1 m arms the bucket is twice the arm's width and covers the crossing: the X is four pieces round it."""
    image, truth = x_mat(arm_m, height_m)
    found = gx.detect(image)
    assert found.x is not None and off_by(found.x, truth) <= max(2.0, 0.01 * ARM_SPAN_M * FOCAL_PX / height_m)
    assert found.bucket is not None and off_by(found.bucket, truth) <= 2.0
    assert found.bucket.width == pytest.approx(0.2 * FOCAL_PX / height_m, rel=0.4)  # (the same line the node's test holds the 0.5 m mat to)


@pytest.mark.parametrize("arm_m", [0.1, 0.2, 0.3])
@pytest.mark.parametrize("height_m", [3.0, 4.0, 5.0, 6.0])
def test_narrow_arms_are_found_with_the_mat_running_out_of_the_picture(arm_m, height_m):
    for offset in ((30.0, -20.0), (-120.0, 60.0)):
        image, truth = x_mat(arm_m, height_m, offset=offset)
        found = gx.detect(image).x
        assert found is not None, offset
        assert off_by(found, truth) <= max(2.0, 0.01 * ARM_SPAN_M * FOCAL_PX / height_m) and angle_error_deg(found.angle_rad, 20.0) <= 3.0
        # With a tip out of the picture the arm's length is not all there: the width reads as the arm's or wider, never narrower.
        assert not found.whole and 0.8 * arm_m <= found.arm_width_m <= 0.5


def test_narrow_arms_are_found_tilted_blurred_dim_and_on_a_round_mat():
    for case in ({"tilt_deg": (8.0, -6.0)}, {"blur_sigma_px": 1.0, "noise_sigma": 4.0}, {"brightness": 0.8}, {"shape": "circle"}, {"bucket": False}):
        for height_m in (6.0, 12.0, 20.0):
            image, truth = x_mat(0.1, height_m, **case)
            found = gx.detect(image)
            assert found.x is not None, (case, height_m)
            assert off_by(found.x, truth) <= max(2.0, 0.01 * ARM_SPAN_M * FOCAL_PX / height_m) + (2.0 if "tilt_deg" in case else 0.0), (case, height_m)
            assert (found.bucket is not None) == case.get("bucket", True) or height_m == 20.0, (case, height_m)  # (from 20 m the bucket is 4 px in the shrunk picture)


def test_on_half_metre_arms_the_ruler_changes_nothing():
    """The mat the detector was built on: every size it goes by is the one it went by before."""
    for height_m in (3.0, 4.0, 6.0, 10.0, 20.0, 30.0):
        for shape in ("square", "circle"):
            image, truth = x_mat(0.5, height_m, shape=shape)
            found = gx.detect(image)
            assert found.x is not None and found.x.arm_width_m >= 0.45, (height_m, shape, found.x)
            assert found.x.span_px == pytest.approx(gx.ARM_LENGTH_OVER_WIDTH * found.x.arm_width_px)  # 13.1 arm widths, as it was
            told = gx.detect(image, arm_width_m=0.5)
            assert told.x.span_px == pytest.approx(gx.ARM_LENGTH_OVER_WIDTH * told.x.arm_width_px)  # 13.1 arm widths, as it was
            assert (told.x.cx, told.x.cy, told.x.score) == (found.x.cx, found.x.cy, found.x.score)
            assert (told.bucket is None) == (found.bucket is None)


def test_the_arms_width_is_remembered_from_the_pictures_with_the_whole_x():
    ruler = gx.ArmRuler()
    assert ruler.arm_width_m is None
    whole = [gx.detect(x_mat(0.1, height_m)[0]) for height_m in (15.0, 14.0, 13.0, 12.0, 11.0)]
    for count, result in enumerate(whole, start=1):
        assert result.x.whole
        ruler.update(result)
        assert (ruler.arm_width_m is None) == (count < gx.RULER_MIN_FRAMES)  # not on the word of one picture
    assert ruler.arm_width_m == pytest.approx(0.1, rel=0.2)
    # A picture with a tip out of it, or with no X, teaches nothing: the width it reads is only an upper bound.
    cut = gx.detect(x_mat(0.1, 4.0)[0])
    assert cut.x is not None and not cut.x.whole
    before = ruler.arm_width_m
    for _ in range(40):
        ruler.update(cut)
        ruler.update(gx.Result())
    assert ruler.arm_width_m == before
    # It is the median of the last few: one wild picture does not move it, a new mat does.
    wild = gx.Result(gx.XDetection(0.0, 0.0, 0.0, 100.0, 5.0, 0.9, {}, 0.5, True))
    ruler.update(wild)
    assert ruler.arm_width_m == pytest.approx(before, rel=0.1)
    for _ in range(gx.RULER_FRAMES):
        ruler.update(wild)
    assert ruler.arm_width_m == 0.5


@pytest.mark.parametrize("arm_m", [0.1, 0.2, 0.3])
def test_hovering_over_the_crossing_with_every_tip_cut_alike_teaches_the_ruler_nothing(arm_m):
    """A sim flight on 0.1 m arms: centred over the mat at 3.4 to 4.6 m the picture cut all four tips alike, the frames
    passed for whole, the arms read 0.13 to 0.15 m, and the bucket then failed its size from 1 m down."""
    detector = gx.Detector()
    for height_m in (15.0, 14.0, 13.0, 12.0, 11.0, 10.0):
        assert detector.detect(sim_mat(arm_m, height_m, offset=(40.0, -25.0))[0]).x.whole
    learned = detector.ruler.arm_width_m
    assert learned == pytest.approx(arm_m, rel=0.2)
    for height_m in (4.6, 4.3, 4.0, 3.8, 3.6, 3.4, 3.2, 3.0, 2.5, 2.0) * 2:
        for rotation_deg in (0.0, 3.0):  # the arms on the picture's diagonals: top and bottom cut all four
            found = detector.detect(sim_mat(arm_m, height_m, rotation_deg=rotation_deg)[0])
            assert found.x is not None and not found.x.whole, (height_m, rotation_deg, found.x.arm_width_m)
    assert detector.ruler.arm_width_m == learned
    # A tip is a tip when the arm stops in the picture with mat beyond it: just inside the picture it still is one.
    image, _ = sim_mat(arm_m, 8.2, rotation_deg=0.0)
    assert gx.detect(image).x.whole


@pytest.mark.parametrize("arm_m", [0.1, 0.2, 0.3])
@pytest.mark.parametrize("height_m", [6.0, 4.0, 3.0, 2.0, 1.5, 1.2, 1.0])
def test_on_narrow_arms_the_buckets_shadow_and_handle_do_not_move_its_centre(arm_m, height_m):
    """On 0.5 m arms the bucket's shadow falls on the arm's green and is not seen. On narrow arms it lies on the white
    beside the bucket: the sim flight's bucket was 10 px (5 cm) off towards it under 3 m."""
    image, truth = sim_mat(arm_m, height_m, offset=(10.0, 5.0), rotation_deg=45.0)
    cx, cy = truth["center_px"]
    scale = SIM_FOCAL_PX / height_m
    radius = 0.1 * scale
    shade = np.zeros(image.shape[:2], np.uint8)
    cv2.circle(shade, (int(round(cx - 1.1 * radius)), int(round(cy))), int(round(0.9 * radius)), 1, -1)  # the shadow, beside it:
    image[shade > 0] = (image[shade > 0] * 0.62).astype(np.uint8)  # the mat's white goes grey in it, an arm's green stays green
    cv2.circle(image, (int(round(cx)), int(round(cy))), int(round(radius)), ORANGE, -1)  # the bucket, over its own shadow's edge
    cv2.line(image, (int(round(cx - 1.15 * radius)), int(round(cy))), (int(round(cx + 1.15 * radius)), int(round(cy))), (60, 60, 60), max(1, int(round(0.012 * scale))))  # its handle, lying across
    found = gx.detect(image, arm_width_m=arm_m)
    assert found.bucket is not None
    assert off_by(found.bucket, truth) <= max(1.5, 0.06 * 2.0 * radius), (found.bucket.cx - cx, found.bucket.cy - cy)
    assert found.bucket.width == pytest.approx(2.0 * radius, rel=0.15)


def test_on_narrow_arms_the_bucket_is_still_found_when_its_rim_makes_it_a_third_bigger():
    """The rim stands 0.2 m over the mat: from 1 m it is a quarter to a third bigger against the arms than its 0.2 m."""
    for height_m, grown in ((1.0, 1.33), (1.2, 1.25), (2.0, 1.11)):
        image, truth = sim_mat(0.1, height_m, bucket=False, offset=(10.0, 5.0))
        cx, cy = truth["center_px"]
        radius = grown * 0.1 * SIM_FOCAL_PX / height_m
        cv2.circle(image, (int(round(cx)), int(round(cy))), int(round(radius)), ORANGE, -1)
        found = gx.detect(image, arm_width_m=0.09)  # (and the sim's 0.1 m arms read 0.085 to 0.09 from 15 m)
        assert found.bucket is not None and off_by(found.bucket, truth) <= 2.0, height_m


@pytest.mark.parametrize("held_m, mat_m", [(0.5, 0.1), (0.1, 0.5), (0.5, 0.2)])
def test_a_wrong_memory_of_the_arms_width_is_put_right_by_the_next_pictures_of_a_whole_x(held_m, mat_m):
    """The flight-safety review: a width remembered from another mat must not keep the detector from ever seeing this one."""
    detector = gx.Detector()
    for _ in range(gx.RULER_FRAMES):
        detector.ruler.update(gx.Result(gx.XDetection(0.0, 0.0, 0.0, 100.0, 5.0, 0.9, {}, held_m, True)))
    assert detector.ruler.arm_width_m == held_m
    for count in range(1, gx.RULER_FRAMES + 1):
        image, truth = sim_mat(mat_m, 12.0 - 0.2 * count, offset=(40.0, -25.0))
        found = detector.detect(image)
        assert found.x is not None and found.x.whole and off_by(found.x, truth) <= 2.0, count  # seen, whatever is remembered
        if count > gx.RULER_FRAMES // 2:
            assert detector.ruler.arm_width_m == pytest.approx(mat_m, rel=0.2), count  # outvoted by the eighth
    image, truth = sim_mat(mat_m, 9.0, offset=(40.0, -25.0))
    found = detector.detect(image)
    assert found.bucket is not None and off_by(found.bucket, truth) <= 2.0
    assert found.x.span_px == pytest.approx(ARM_SPAN_M * SIM_FOCAL_PX / 9.0, rel=0.15)


@pytest.mark.parametrize("mat_m", [0.1, 0.2, 0.3])
def test_a_wide_memory_is_outvoted_on_a_narrow_mat_from_every_height_that_shows_the_whole_x(mat_m):
    """The review's second round: nearer, a wide arms' search may still fit the narrow X, and that must not stop the memory being put right."""
    # (The arms on the picture's diagonals: the whole X is in the sim camera's picture from about 5.5 m up.)
    for height_m, offset in ((12.0, (15.0, -10.0)), (10.0, (15.0, -10.0)), (8.0, (15.0, -10.0)), (7.0, (0.0, 0.0)), (6.5, (-30.0, 10.0)), (6.0, (20.0, 5.0)), (5.8, (0.0, 0.0))):
        detector = gx.Detector()
        for _ in range(gx.RULER_FRAMES):
            detector.ruler.update(gx.Result(gx.XDetection(0.0, 0.0, 0.0, 100.0, 5.0, 0.9, {}, 0.5, True)))
        for _ in range(gx.RULER_FRAMES // 2 + 1):
            found = detector.detect(sim_mat(mat_m, height_m, offset=offset, rotation_deg=0.0)[0])
            assert found.x is not None and found.x.whole, (height_m, offset)
        assert detector.ruler.arm_width_m == pytest.approx(mat_m, rel=0.2), (height_m, offset)


@pytest.mark.parametrize("arm_m", ARMS_M)
def test_down_a_descent_the_bucket_is_found_at_every_height_whatever_the_arms_width(arm_m):
    """A flight comes to the mat from above and goes down on the bucket: the sim's camera, 15 m to 0.9 m."""
    detector = gx.Detector()
    for height_m in (15.0, 14.0, 13.0, 12.0, 11.0, 10.0, 9.0, 8.0):
        image, truth = sim_mat(arm_m, height_m, offset=(40.0, -25.0))
        found = detector.detect(image)
        assert found.x is not None and found.x.whole, height_m
    assert detector.ruler.arm_width_m == pytest.approx(arm_m, rel=0.2)
    for height_m in (6.0, 5.0, 4.0, 3.0, 2.5, 2.0, 1.5, 1.2, 1.0, 0.9):
        for offset in ((0.0, 0.0), (60.0, -30.0)):
            image, truth = sim_mat(arm_m, height_m, offset=offset)
            found = detector.detect(image)
            assert found.bucket is not None, (height_m, offset)
            assert off_by(found.bucket, truth) <= 2.0, (height_m, offset)
            assert found.bucket.width == pytest.approx(0.2 * SIM_FOCAL_PX / height_m, rel=0.12), (height_m, offset)
            if found.x is not None:
                assert off_by(found.x, truth) <= max(2.0, 0.01 * ARM_SPAN_M * SIM_FOCAL_PX / height_m), (height_m, offset)


@pytest.mark.parametrize("arm_m", [0.1, 0.2, 0.3])
def test_with_narrow_arms_remembered_the_bucket_is_still_held_to_the_x(arm_m):
    """The flight-safety review's line for the near field, on narrow arms: on the crossing, and a bucket's size."""
    bucket_px = 0.2 * SIM_FOCAL_PX / 1.5
    image, truth = sim_mat(arm_m, 1.5, bucket=False)
    cx, cy = truth["center_px"]
    # The bucket where it should be is found; the same mat with nothing on it gives nothing.
    right = image.copy()
    cv2.circle(right, (int(round(cx)), int(round(cy))), int(round(bucket_px / 2)), ORANGE, -1)
    assert gx.detect(right, arm_width_m=arm_m).bucket is not None
    assert gx.detect(image, arm_width_m=arm_m).bucket is None
    # A thing on the crossing far too big, or far too small, for a bucket.
    for radius in (int(round(1.3 * bucket_px)), int(round(0.12 * bucket_px))):
        wrong = image.copy()
        cv2.circle(wrong, (int(round(cx)), int(round(cy))), radius, ORANGE, -1)
        assert gx.detect(wrong, arm_width_m=arm_m).bucket is None, radius
    # A thing of a bucket's size along one arm, 0.9 m from the crossing, or on the bare mat between the arms.
    step = 0.9 * SIM_FOCAL_PX / 1.5
    for angle_deg in (45.0 + 20.0, 90.0 + 20.0):
        angle = math.radians(angle_deg)
        spot = (int(round(cx + step * math.cos(angle))), int(round(cy - step * math.sin(angle))))
        aside = image.copy()
        cv2.circle(aside, spot, int(round(bucket_px / 2)), ORANGE, -1)
        found = gx.detect(aside, arm_width_m=arm_m).bucket
        assert found is None or math.hypot(found.cx - spot[0], found.cy - spot[1]) > 20.0, angle_deg


@pytest.mark.parametrize("arm_m", [0.1, 0.2, 0.3])
def test_with_narrow_arms_remembered_what_is_not_the_mat_is_still_nothing(arm_m):
    """Narrow arms are little of a picture from close by, so less green is asked of it: grass, targets and markers must still not pass for the mat."""
    rng = np.random.default_rng(5)
    grass = np.clip(np.array([60, 140, 70], dtype=np.float32) + rng.normal(0.0, 18.0, (360, 640, 3)), 0, 255).astype(np.uint8)
    cv2.circle(grass, (320, 180), 40, ORANGE, -1)  # an orange ball on grass
    assert gx.detect(grass, arm_width_m=arm_m) == gx.Result()
    for target, mpp in ((synth_targets.Bullseye(), 1.5 / SIM_FOCAL_PX), (synth_targets.Bullseye(), 4.0 / SIM_FOCAL_PX), (synth_targets.NumberedMarker(digit=8), 0.002), (synth_targets.SurveyMarker(digit=4), 0.002)):
        image, _ = synth_targets.render(target, synth_targets.RenderOptions(width=640, height=360, mpp=mpp, background="noise", supersample=2), seed=1)
        assert gx.detect(image, arm_width_m=arm_m) == gx.Result(), target.name
    # The delivery's red-and-white target on green ground, from close: a red disc ringed in white.
    for height_m in (1.0, 2.0, 3.0, 5.0):
        ground = np.clip(np.array([60, 140, 70], dtype=np.float32) + rng.normal(0.0, 14.0, (360, 640, 3)), 0, 255).astype(np.uint8)
        options = synth_targets.RenderOptions(width=640, height=360, mpp=height_m / SIM_FOCAL_PX, background="plain", background_color=(70, 140, 60), supersample=2)
        target, _ = synth_targets.render(synth_targets.Bullseye(size_m=1.5), options, seed=1)
        mask = np.abs(target.astype(int) - np.array([60, 140, 70])).sum(axis=2) > 40
        ground[mask] = target[mask]
        assert gx.detect(ground, arm_width_m=arm_m) == gx.Result(), height_m
    # A white sheet on grass with an orange thing on it and no arms at all.
    sheet = np.clip(np.array([60, 140, 70], dtype=np.float32) + rng.normal(0.0, 14.0, (360, 640, 3)), 0, 255).astype(np.uint8)
    cv2.rectangle(sheet, (40, 20), (600, 340), (240, 240, 240), -1)
    cv2.circle(sheet, (320, 180), 26, ORANGE, -1)
    assert gx.detect(sheet, arm_width_m=arm_m).bucket is None
    # A coloured thing on grey ground beside the mat (tarmac, gravel), the picture still mostly mat: the mat's white
    # in shade counts as mat round a bucket, dark grey ground does not. (The flight-safety review's second round.)
    for height_m in (1.5, 2.5):
        beside, truth = sim_mat(arm_m, height_m, bucket=False, offset=(-150.0, 0.0))
        beside[:, 470:] = (85, 85, 85)
        cv2.circle(beside, (540, 180), int(round(0.1 * SIM_FOCAL_PX / height_m)), ORANGE, -1)
        found = gx.detect(beside, arm_width_m=arm_m).bucket
        assert found is None or abs(found.cx - 540) > 30.0, height_m
    # A shadow or a hook's rod over a narrow crossing is not a bucket.
    image, truth = sim_mat(arm_m, 6.0, bucket=False)
    cx, cy = (int(round(value)) for value in truth["center_px"])
    rod = image.copy()
    cv2.line(rod, (cx - 30, cy - 4), (cx + 30, cy + 4), (40, 40, 40), 5)
    assert gx.detect(rod, arm_width_m=arm_m).bucket is None


def test_a_few_hundred_renders_of_narrow_arms_and_no_false_alarm_on_the_negatives():
    """The spec's lines on 0.1 m arms from 3 to 25 m, each picture by itself and with the arm's width remembered.

    Not to the spec's 30 m: above about 24 m a 0.1 m arm is little over a pixel wide in the shrunk picture and the X
    is lost (293 of 300 over 3 to 30 m, every miss above 24 m: docs/results/2026-12-26-recovery-real-detector.md).
    """
    sys.path.insert(0, str(SRC.parent / "tools"))
    import green_x_try

    report = green_x_try.evaluate(count=120, negatives=80, seed=4, arm_width_m=0.1, max_height_m=25.0)
    assert report["recall"] >= 0.98 and report["false_alarms"] == [] and report["false_buckets"] == 0, report["misses"]
    remembered = green_x_try.evaluate(count=40, negatives=80, seed=4, arm_width_m=0.1, known_arm=True, max_height_m=25.0)
    assert remembered["recall"] >= 0.98 and remembered["false_alarms"] == [] and remembered["false_buckets"] == 0, remembered["misses"]
