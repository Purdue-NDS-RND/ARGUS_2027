"""REC-5: optical-flow odometry (drone_target_cv/flow_odometry.py), on pictures made here. No ROS; numpy and cv2."""

import math
import sys
import types
from pathlib import Path

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

sys.path.insert(0, str(Path(__file__).resolve().parent))

import flow_receiver as receiver  # noqa: E402
from drone_target_cv import flow_odometry as fo  # noqa: E402

FOCAL = 233.87  # the sim's flow camera at 320 px wide
LEVEL = fo.Attitude(0.0, 0.0, 0.0)


def ground(seed=1, size=(600, 800)):
    """A ground with texture at several scales, larger than the picture so that it can be slid under the camera."""
    rng = np.random.default_rng(seed)
    coarse = cv2.resize(rng.normal(0.0, 1.0, (size[0] // 20, size[1] // 20)).astype(np.float32), (size[1], size[0]), interpolation=cv2.INTER_CUBIC)
    fine = cv2.GaussianBlur(rng.normal(0.0, 1.0, size).astype(np.float32), (0, 0), 1.5)
    return np.clip(120 + 35 * coarse + 40 * fine, 0, 255).astype(np.float32)


def view(field, dx=0.0, dy=0.0):
    """The camera's 320 x 200 picture with the ground's content moved by (dx, dy) pixels (x right, y down)."""
    x0, y0 = (field.shape[1] - fo.WIDTH) / 2.0, (field.shape[0] - fo.HEIGHT) / 2.0
    move = np.float32([[1, 0, -(x0 - dx)], [0, 1, -(y0 - dy)]])
    return cv2.warpAffine(field, move, (fo.WIDTH, fo.HEIGHT), flags=cv2.INTER_LINEAR)


def fed(frames, attitudes=None, height=10.0, dt=1.0 / 30.0, corners_only=False, apart=4):
    odometry = fo.FlowOdometry(FOCAL, frames_apart=apart)
    out = []
    for index, frame in enumerate(frames):
        attitude = LEVEL if attitudes is None else attitudes[index]
        out.append(odometry.add(frame, int(index * dt * 1e9) + 1, attitude, height, corners_only))
    return out


def test_the_shift_of_the_picture_is_found_to_a_tenth_of_a_pixel():
    field = ground()
    for dx, dy in ((3.0, 0.0), (0.0, -4.5), (2.3, 1.7), (-6.0, 5.0), (0.4, -0.3)):
        found = fo.shift_between(view(field), view(field, dx, dy))
        assert found[0] == pytest.approx(dx, abs=0.12) and found[1] == pytest.approx(dy, abs=0.12) and found[2] > 0.3, (dx, dy)


def test_flying_forward_and_right_is_metres_a_second_scaled_by_the_height():
    """At 10 m with the sim's lens a pixel is 4.3 cm: 2 m/s forward moves the content 1.56 px a frame at 30 Hz, towards the tail."""
    field = ground()
    per_frame = 2.0 * FOCAL / 10.0 / 30.0
    frames = [view(field, dx=0.0, dy=per_frame * index) for index in range(10)]  # content moving down the picture: the vehicle goes forward
    samples = fed(frames)
    assert samples[:4] == [None] * 4 and all(sample is not None for sample in samples[4:])
    last = samples[-1]
    assert last.quality > 100 and last.why == "" and last.forward_mps == pytest.approx(2.0, abs=0.08) and last.right_mps == pytest.approx(0.0, abs=0.08)
    assert last.dt_s == pytest.approx(4 / 30.0) and last.shift_px[1] == pytest.approx(4 * per_frame, abs=0.15)
    # The same picture motion from half the height is half the speed.
    assert fed(frames, height=5.0)[-1].forward_mps == pytest.approx(1.0, abs=0.05)
    # Content moving left: the vehicle goes right. Facing north (yaw 90 degrees), right is east.
    right = fed([view(field, dx=-per_frame * index) for index in range(10)], attitudes=[fo.Attitude(0.0, 0.0, math.pi / 2)] * 10)[-1]
    assert right.right_mps == pytest.approx(2.0, abs=0.08) and right.forward_mps == pytest.approx(0.0, abs=0.08)
    assert right.east_mps == pytest.approx(2.0, abs=0.08) and right.north_mps == pytest.approx(0.0, abs=0.08)
    assert fo.to_east_north(1.0, 0.0, 0.0) == pytest.approx((1.0, 0.0)) and fo.to_east_north(1.0, 0.0, math.pi / 2) == pytest.approx((0.0, 1.0))
    assert fo.to_east_north(0.0, 1.0, 0.0) == pytest.approx((0.0, -1.0))  # facing east, right is south


def test_turning_is_taken_out_a_hover_that_pitches_and_rolls_is_not_flying():
    """Nose up by 0.02 rad swings the picture 4.7 px towards the tail: without the attitude that would be 1.5 m/s forward at 10 m."""
    field = ground()
    pitch = [0.005 * index for index in range(10)]
    frames = [view(field, dy=FOCAL * angle) for angle in pitch]
    turning = fed(frames, attitudes=[fo.Attitude(0.0, angle, 0.0) for angle in pitch])[-1]
    assert turning.rotation_px[1] == pytest.approx(FOCAL * 0.02, abs=0.01) and abs(turning.forward_mps) < 0.08 and abs(turning.right_mps) < 0.08 and turning.quality > 100
    blind = fed(frames)[-1]  # the same pictures with the attitude held level: read as flight
    assert blind.forward_mps == pytest.approx(FOCAL * 0.02 * 10.0 / (FOCAL * 4 / 30.0), abs=0.1) and blind.forward_mps > 1.4
    roll = [0.004 * index for index in range(10)]
    rolled = fed([view(field, dx=FOCAL * angle) for angle in roll], attitudes=[fo.Attitude(angle, 0.0, 0.0) for angle in roll])[-1]
    assert rolled.rotation_px[0] == pytest.approx(FOCAL * 0.016, abs=0.01) and abs(rolled.right_mps) < 0.08
    # Flying and turning at once: the flight is what is left.
    both = [view(field, dx=FOCAL * roll[index], dy=1.5 * index + FOCAL * pitch[index]) for index in range(10)]
    moving = fed(both, attitudes=[fo.Attitude(roll[index], pitch[index], 0.0) for index in range(10)])[-1]
    assert moving.forward_mps == pytest.approx(1.5 * 4 * 10.0 / (FOCAL * 4 / 30.0), abs=0.1) and abs(moving.right_mps) < 0.1


def test_the_two_pictures_are_as_far_apart_in_time_as_the_motion_allows():
    """Found in the sim: over 50 ms a tenth of a pixel is 0.13 m/s at 15 m. A slow picture is followed over four frames; a fast one over as many as it can be."""
    field = ground(size=(600, 2000))
    slow = fed([view(field, dx=-2.0 * index) for index in range(10)], dt=0.05)[-1]
    assert slow.dt_s == pytest.approx(0.2) and slow.shift_px[0] == pytest.approx(-8.0, abs=0.2) and slow.right_mps == pytest.approx(2.0 * 10.0 / (FOCAL * 0.05), abs=0.06)
    fast = fed([view(field, dx=-30.0 * index) for index in range(10)], dt=0.05)[-1]  # 120 px over four frames is too far; 60 px over two is not
    assert fast.dt_s == pytest.approx(0.1) and fast.shift_px[0] == pytest.approx(-60.0, abs=0.3) and fast.quality > 0
    faster = fed([view(field, dx=-50.0 * index) for index in range(10)], dt=0.05)[-1]  # only neighbours can be followed
    assert faster.dt_s == pytest.approx(0.05) and faster.right_mps == pytest.approx(50.0 * 10.0 / (FOCAL * 0.05), rel=0.02)
    # The finer velocity of the long baseline: the same half-pixel of noise in the shift is a quarter of the error.
    assert 0.5 * 10.0 / (FOCAL * slow.dt_s) == pytest.approx(0.25 * 0.5 * 10.0 / (FOCAL * faster.dt_s))


def test_a_bare_surface_and_a_picture_that_cannot_be_followed_have_no_quality_and_no_velocity():
    flat = np.full((fo.HEIGHT, fo.WIDTH), 128.0, np.float32)
    noise = np.random.default_rng(3).normal(0.0, 1.0, (10, fo.HEIGHT, fo.WIDTH)).astype(np.float32)
    bare = fed([flat + noise[index] for index in range(10)])[-1]  # a flat grey with the sensor's own noise
    assert bare.quality == 0 and bare.why == "no texture in the picture (a bare surface)" and (bare.forward_mps, bare.right_mps, bare.east_mps) == (0.0, 0.0, 0.0)
    field = ground()
    unrelated = fed([view(ground(seed=index + 10)) for index in range(10)])[-1]  # every frame another ground: nothing to follow
    assert unrelated.quality == 0 and ("weak" in unrelated.why or "too far" in unrelated.why)
    jumped = fed([view(ground(size=(600, 2000)), dx=95.0 * index) for index in range(10)])[-1]  # 95 px a frame: too far even between neighbours
    assert jumped.quality == 0
    still = fed([view(field)] * 10)
    assert still[-1].quality == 255 and abs(still[-1].forward_mps) < 0.01
    # No height, a height outside the band, no attitude, frames too far apart: said, with no velocity.
    assert fed([view(field)] * 6, height=None)[-1].why == "no height above the ground to scale the flow with"
    assert "outside 0.3 to 40 m" in fed([view(field)] * 6, height=0.1)[-1].why and "outside" in fed([view(field)] * 6, height=float("nan"))[-1].why
    assert fed([view(field)] * 6, attitudes=[None] * 6)[-1].why == "no attitude at the frames' times to take the turning out with"
    assert fed([view(field)] * 6, dt=0.2)[-1].dt_s == pytest.approx(0.4)  # frames 0.2 s apart: the two half a second or less apart are used
    assert fed([view(field)] * 6, dt=0.6)[-1].why == "the frames are 0.60 s apart"  # even neighbours are too far apart in time
    assert fo.quality_of(0.0) == 0 and fo.quality_of(fo.MIN_RESPONSE) == 1 and fo.quality_of(0.9) == 255 and 1 < fo.quality_of(0.3) < 255


def test_with_the_hook_or_the_bucket_in_view_the_corner_patches_follow_the_ground_and_not_it():
    """A bucket hanging under the camera fills the middle and swings its own way; the ground moves under the corners."""
    field = ground()

    def with_bucket(index):
        frame = view(field, dy=1.5 * index)  # the ground: 1.5 px a frame towards the tail
        cv2.circle(frame, (160 + 3 * index, 100 - 2 * index), 40, 230.0, -1)  # the bucket: its own motion, across the middle
        cv2.circle(frame, (160 + 3 * index, 100 - 2 * index), 22, 40.0, -1)
        return frame

    frames = [with_bucket(index) for index in range(10)]
    corners = fed(frames, corners_only=True)[-1]
    assert corners.quality > 0 and corners.patches >= 5 and corners.shift_px == pytest.approx((0.0, 6.0), abs=0.3)
    assert corners.forward_mps == pytest.approx(6.0 * 10.0 / (FOCAL * 4 / 30.0), abs=0.15)
    whole = fed(frames)[-1]
    assert whole is not None  # (the whole picture may or may not be pulled by so small a bucket: the border patches are the rule under a load)
    # Corners with nothing to follow under them: no quality, and it says how many had texture.
    flat = np.full((fo.HEIGHT, fo.WIDTH), 128.0, np.float32)
    assert fed([flat] * 6, corners_only=True)[-1].why == "only 0 of the eight border patches have texture to follow"
    # Patches that each go their own way (the ground is not one plane, or nothing in view is ground): no quality.
    def torn(index):
        frame = view(field)
        frame[:66, :106] = view(field, dx=3.0 * index)[:66, :106]
        frame[:66, 106:212] = view(field, dx=-3.0 * index)[:66, 106:212]
        frame[:66, 212:] = view(field, dy=3.0 * index)[:66, 212:]
        frame[132:, :106] = view(field, dy=-3.0 * index)[132:, :106]
        frame[132:, 212:] = view(field, dx=2.0 * index, dy=2.0 * index)[132:, 212:]
        return frame

    torn_sample = fed([torn(index) for index in range(10)], corners_only=True)[-1]
    assert torn_sample.quality == 0 and "disagree" in torn_sample.why
    # A carried bucket as wide as it is in the sim's flow camera (90 px of the 320), reaching into the patches beside the middle: the border still gives the ground.
    def big_bucket(index):
        frame = view(field, dx=-1.0 * index, dy=1.2 * index)
        cv2.circle(frame, (160, 100), 45, 235.0, -1)  # it does not move in the picture: it hangs from the vehicle
        cv2.circle(frame, (160, 100), 30, 60.0, -1)
        return frame

    carried = fed([big_bucket(index) for index in range(10)], corners_only=True)[-1]
    frames_between = round(carried.dt_s * 30.0)
    assert carried.quality > 0 and carried.patches >= 5 and carried.shift_px == pytest.approx((-1.0 * frames_between, 1.2 * frames_between), abs=0.4)


def test_coming_down_or_turning_while_flying_does_not_bias_the_velocity():
    """Found in the sim: descending through the transit, the picture grows, the border patches move outward, and the shift read was pixels off."""

    def zoomed(index, grow_per_frame=0.01, turn_per_frame=0.0, dx=0.0, dy=0.0):
        centre = (fo.WIDTH - 1) / 2.0, (fo.HEIGHT - 1) / 2.0
        scale, angle = 1.0 + grow_per_frame * index, turn_per_frame * index
        cos, sin = scale * math.cos(angle), scale * math.sin(angle)
        x0, y0 = (field.shape[1] - fo.WIDTH) / 2.0, (field.shape[0] - fo.HEIGHT) / 2.0
        # picture (u, v) -> field: undo the shift, the growing and the turning about the picture's middle
        inverse = np.linalg.inv(np.array([[cos, -sin, centre[0] - cos * centre[0] + sin * centre[1] + dx * index], [sin, cos, centre[1] - sin * centre[0] - cos * centre[1] + dy * index], [0.0, 0.0, 1.0]]))
        to_field = np.array([[1.0, 0.0, x0], [0.0, 1.0, y0], [0.0, 0.0, 1.0]]) @ inverse
        return cv2.warpAffine(field, to_field[:2].astype(np.float32), (fo.WIDTH, fo.HEIGHT), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)

    field = ground()
    # A descent (the picture grows 1% a frame) while flying forward 1.5 px a frame: the shift at the middle is the flight's.
    descending = fed([zoomed(index, dy=1.5) for index in range(10)], corners_only=True, dt=0.05)[-1]
    expected = 1.5 * (9 - 5 * 1.09 / 1.05)  # the picture's middle between the fifth and the ninth frame: the growing stretches the shift already made
    assert descending.quality > 0 and descending.patches >= 6 and descending.shift_px == pytest.approx((0.0, expected), abs=0.4)
    # A hover that comes straight down: no velocity over the ground, though every border patch moves outward by up to 5 px.
    straight_down = fed([zoomed(index) for index in range(10)], corners_only=True, dt=0.05)[-1]
    assert straight_down.quality > 0 and math.hypot(*straight_down.shift_px) < 0.4 and abs(straight_down.forward_mps) < 0.1
    # Yawing on the spot (0.5 degrees a frame): the patches move round the middle, and the middle does not move.
    yawing = fed([zoomed(index, grow_per_frame=0.0, turn_per_frame=math.radians(0.5)) for index in range(10)], corners_only=True, dt=0.05)[-1]
    assert yawing.quality > 0 and math.hypot(*yawing.shift_px) < 0.4
    # The fit itself: translation, growing and turning are told apart, and two patches on the bucket are left out.
    spots = [(-107.0, -67.0), (0.0, -67.0), (107.0, -67.0), (-107.0, 0.0), (107.0, 0.0), (-107.0, 67.0), (0.0, 67.0), (107.0, 67.0)]
    moved = [(2.0 + 0.03 * x - 0.01 * y, -1.0 + 0.03 * y + 0.01 * x, 0.5, x, y) for x, y in spots]
    shift, agreeing = fo.fit_motion(moved)
    assert shift == pytest.approx((2.0, -1.0), abs=1e-6) and len(agreeing) == 8
    on_the_bucket = moved[:6] + [(0.0, 0.0, 0.9, 0.0, 67.0), (0.3, -0.2, 0.9, 107.0, 67.0)]
    shift, agreeing = fo.fit_motion(on_the_bucket)
    assert shift == pytest.approx((2.0, -1.0), abs=0.05) and len(agreeing) == 6
    half_and_half = moved[:4] + [(0.0, 0.0, 0.9, x, y) for x, y in spots[4:]]  # four on the ground and four on a load that fills half the picture
    split = fo.fit_motion(half_and_half)  # no clear majority: no answer, or the ground's to within half a pixel, and never the load's
    assert split is None or math.hypot(split[0][0] - 2.0, split[0][1] + 1.0) < 0.6
    assert fo.fit_motion(moved[:4]) is None  # too few patches to say: a majority of the eight is asked for
    scattered = [(float(7 * index % 11) - 5.0, float(5 * index % 13) - 6.0, 0.5, x, y) for index, (x, y) in enumerate(spots)]
    assert fo.fit_motion(scattered) is None  # patches that agree on nothing


def test_a_larger_or_coloured_frame_is_shrunk_to_the_flow_picture_and_a_clock_that_steps_back_starts_again():
    field = ground(size=(1200, 1600))
    big = cv2.cvtColor(np.clip(field[200:1000, 160:1440], 0, 255).astype(np.uint8), cv2.COLOR_GRAY2BGR)  # 1280 x 800, three channels
    picture = fo.prepare(big)
    assert picture.shape == (fo.HEIGHT, fo.WIDTH) and picture.dtype == np.float32
    odometry = fo.FlowOdometry(FOCAL)
    for index in range(5):
        sample = odometry.add(view(ground()), 1_000_000_000 + index * 33_000_000, LEVEL, 10.0)
    assert sample is not None
    assert odometry.add(view(ground()), 900_000_000, LEVEL, 10.0) is None  # an older stamp: the held frames are dropped
    assert [odometry.add(view(ground()), 900_000_000 + (index + 1) * 33_000_000, LEVEL, 10.0) is None for index in range(4)] == [True, True, True, False]
    with pytest.raises(ValueError):
        fo.FlowOdometry(0.0)


# --- The sample as MAVLink's OPTICAL_FLOW, read by the model of MAVROS and ArduPilot 4.6.3 in flow_receiver.py ---

TAIL_UP_MOUNT = ((0.0, 1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, -1.0))  # the picture's top to the tail: its x is the vehicle's left, its y its front
LEFT_UP_MOUNT = ((1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, -1.0))  # turned a quarter: the picture's x is the vehicle's front, its y its right
SENT_FROM_NS = 184_000_000_000


def exact_sample(stamp_ns, dt_s, height_m, forward=0.0, right=0.0, roll_rate=0.0, pitch_rate=0.0, quality=200):
    """A sample of exactly this motion, as the nose-up camera pictures it: flying forward moves the content towards the tail (+y), flying
    right moves it left (-x); the right side going down moves it right (+x), the nose going up moves it towards the tail (+y)."""
    turned = (FOCAL * roll_rate * dt_s, FOCAL * pitch_rate * dt_s)
    shift = (turned[0] - right * FOCAL * dt_s / height_m, turned[1] + forward * FOCAL * dt_s / height_m)
    return fo.FlowSample(stamp_ns, dt_s, quality, "", shift, turned, forward, right, forward, -right, height_m, 0)


def as_message(fields):
    """The fields as the mavros_msgs/OpticalFlow the node fills from them."""
    return types.SimpleNamespace(flow=types.SimpleNamespace(x=fields["flow"][0], y=fields["flow"][1]), quality=fields["quality"])


def sent_exactly(hz, seconds, height_m, **motion):
    """(when it left, the message) for a steady motion sampled exactly, one message for each frame at `hz`, each from two frames four apart."""
    messages, sent = fo.OpticalFlowMessages(FOCAL), []
    for index in range(int(seconds * hz) + 1):
        leaves_ns = SENT_FROM_NS + round(index * 1.0e9 / hz)
        sent.append((leaves_ns, as_message(messages.fields(exact_sample(leaves_ns, 4.0 / hz, height_m, **motion), leaves_ns))))
    return sent


def mean(values):
    return sum(values) / len(values)


@pytest.mark.parametrize("hz", (20, 120))
@pytest.mark.parametrize("height_m", (3.0, 5.0, 10.0))
@pytest.mark.parametrize("forward, right", ((1.0, 0.0), (0.0, 1.0)))
def test_the_flight_controller_reads_one_metre_a_second_within_one_count_of_the_message(hz, height_m, forward, right):
    sent = sent_exactly(hz, 2.0, height_m, forward=forward, right=right)
    readings = receiver.received(sent)
    assert len(readings) == len(sent) and all(reading.messages == 1 for reading in readings)
    one_count = receiver.one_count_mps(height_m, 1.0 / hz)  # 0.5 m/s at 10 m and 20 messages a second, 0.025 m/s at 3 m and 120
    read = [reading.velocity(height_m) for reading in readings[1:]]
    assert max(abs(velocity[0] - forward) for velocity in read) <= one_count and max(abs(velocity[1] - right) for velocity in read) <= one_count, read[:6]
    # What rounding to a whole count leaves is carried into the next message: over the two seconds nothing is lost.
    assert mean([velocity[0] for velocity in read]) == pytest.approx(forward, abs=0.02) and mean([velocity[1] for velocity in read]) == pytest.approx(right, abs=0.02)
    assert not readings[0].taken and all(reading.taken for reading in readings[1:])  # the first message has no time before it to be scaled by


@pytest.mark.parametrize("hz", (20, 120))
@pytest.mark.parametrize("roll_rate, pitch_rate", ((0.3, 0.0), (0.0, 0.3), (-0.2, 0.25)))
def test_turning_stays_in_the_message_and_the_flight_controllers_own_gyro_makes_it_no_velocity(hz, roll_rate, pitch_rate):
    """A hover that rolls and pitches. The node's own velocity has the turning taken out; the message must not, because the reader takes it out again."""
    height_m = 5.0
    one_count = receiver.one_count_mps(height_m, 1.0 / hz)
    readings = receiver.received(sent_exactly(hz, 2.0, height_m, roll_rate=roll_rate, pitch_rate=pitch_rate), gyro=lambda time_s: (roll_rate, pitch_rate))[1:]
    assert all(reading.taken for reading in readings)
    for reading in readings:
        assert reading.flow_rate[0] == pytest.approx(roll_rate, abs=1.0 / hz) and reading.flow_rate[1] == pytest.approx(pitch_rate, abs=1.0 / hz)  # the turning is in it
        assert abs(reading.velocity(height_m)[0]) <= one_count and abs(reading.velocity(height_m)[1]) <= one_count
    assert mean([reading.velocity(height_m)[0] for reading in readings]) == pytest.approx(0.0, abs=0.02)
    assert mean([reading.velocity(height_m)[1] for reading in readings]) == pytest.approx(0.0, abs=0.02)
    # Flying while turning: what the gyro leaves is the flight.
    flying = receiver.received(sent_exactly(hz, 2.0, height_m, forward=1.0, right=-0.5, roll_rate=roll_rate, pitch_rate=pitch_rate), gyro=lambda time_s: (roll_rate, pitch_rate))[1:]
    assert mean([reading.velocity(height_m)[0] for reading in flying]) == pytest.approx(1.0, abs=0.02) and mean([reading.velocity(height_m)[1] for reading in flying]) == pytest.approx(-0.5, abs=0.02)
    assert all(abs(reading.velocity(height_m)[0] - 1.0) <= one_count and abs(reading.velocity(height_m)[1] + 0.5) <= one_count for reading in flying)


def test_the_first_message_and_the_first_after_a_gap_carry_no_quality():
    """The flight controller cannot scale a message with no message less than 0.5 s before it: it reads it as standing still, with the quality it came with."""
    backend = receiver.ApOpticalFlowMav()
    backend.handle_msg(100_000_000, 7, -3, 200)
    still = backend.update(100.0, (0.2, 0.1))
    assert still.taken and still.velocity(10.0) == (0.0, 0.0) and still.body_rate == (0.0, 0.0)  # the reader's side of it: a message that came with quality is used
    messages = fo.OpticalFlowMessages(FOCAL)
    leaves, qualities = SENT_FROM_NS, []
    for wait_ms in (0, 50, 50, 600, 50, 50, 450, 50, 499, 50):
        leaves += wait_ms * 1_000_000
        fields = messages.fields(exact_sample(leaves, 0.2, 10.0, forward=1.0), leaves)
        qualities.append(fields["quality"])
        if fields["quality"] == 0:
            assert fields["flow"] == (0.0, 0.0) and fields["flow_comp_m"] == (0.0, 0.0) and fields["flow_rate"] == (0.0, 0.0)
    # 450 and 499 ms are short of the flight controller's 0.5 s on this clock, and may not be on its own: they count as gaps too.
    assert qualities == [0, 200, 200, 0, 200, 200, 0, 200, 0, 200] and fo.MESSAGE_GAP_S < receiver.TIMEOUT_S
    back = fo.OpticalFlowMessages(FOCAL)  # a clock that steps back starts again
    assert back.fields(exact_sample(1, 0.2, 10.0, forward=1.0), SENT_FROM_NS)["quality"] == 0 and back.fields(exact_sample(2, 0.2, 10.0, forward=1.0), SENT_FROM_NS + 50_000_000)["quality"] == 200
    assert back.fields(exact_sample(3, 0.2, 10.0, forward=1.0), SENT_FROM_NS - 1_000_000_000)["quality"] == 0
    assert back.fields(exact_sample(4, 0.2, 10.0, forward=1.0), SENT_FROM_NS - 950_000_000)["quality"] == 200
    back.reset()  # the last message did not leave
    assert back.fields(exact_sample(5, 0.2, 10.0, forward=1.0), SENT_FROM_NS - 900_000_000)["quality"] == 0


def test_a_message_too_soon_after_the_last_is_not_sent_and_the_next_is_scaled_by_the_time_since_the_one_that_was():
    """Messages inside one of the flight controller's updates are averaged, and the mean is multiplied by the time since the update before.

    The node handles the frames that waited for a pose together: four messages, each scaled for the 1/120 s between its frames (1 m/s at
    10 m is 12 counts), leaving together 30 times a second, are read as 4 m/s. So a message is scaled by the time since the last one left.
    """
    together = [(SENT_FROM_NS + round(group * 1.0e9 / 30) + nth * 200_000, types.SimpleNamespace(flow=types.SimpleNamespace(x=0.0, y=-12.0), quality=200)) for group in range(3) for nth in range(4)]
    four_times = receiver.received(together)[-1]
    assert four_times.messages == 4 and four_times.velocity(10.0)[0] == pytest.approx(4.0, abs=0.05)
    messages = fo.OpticalFlowMessages(FOCAL)
    sent = []
    for after_ms in (0, 50, 51, 100, 150):
        leaves = SENT_FROM_NS + after_ms * 1_000_000
        fields = messages.fields(exact_sample(leaves, 0.2, 10.0, forward=1.0), leaves)
        if fields is not None:
            sent.append((leaves, as_message(fields)))
    assert [(leaves - SENT_FROM_NS) // 1_000_000 for leaves, _ in sent] == [0, 50, 100, 150] and fo.MIN_BETWEEN_MESSAGES_S > 1.0 / receiver.UPDATE_HZ
    assert [reading.velocity(10.0)[0] for reading in receiver.received(sent)[1:]] == pytest.approx([1.0, 1.0, 1.0], abs=1e-3)
    # Messages that leave unevenly are each scaled by their own time: the flight controller's clock sees the same times.
    uneven, sent = fo.OpticalFlowMessages(FOCAL), []
    for after_ms in (0, 20, 100, 120, 200, 230, 300):
        leaves = SENT_FROM_NS + after_ms * 1_000_000
        sent.append((leaves, as_message(uneven.fields(exact_sample(leaves, 0.2, 10.0, forward=1.0), leaves))))
    read = [reading.velocity(10.0)[0] for reading in receiver.received(sent)[1:]]
    assert mean(read) == pytest.approx(1.0, abs=0.1) and all(abs(value - 1.0) <= 10.0 * 0.08 for value in read), read  # one count is at most 0.8 m/s at these times


def test_what_rounding_to_a_whole_count_leaves_is_carried_so_a_slow_drift_is_not_sent_as_standing_still():
    """0.2 m/s at 10 m and 20 messages a second is 0.4 of a count: rounded by itself it would be 0 for ever."""
    sent = sent_exactly(20, 5.0, 10.0, right=0.2)
    counts = [message.flow.x for _, message in sent[1:]]
    assert set(counts) == {0.0, -1.0} and all(message.flow.y == 0.0 for _, message in sent)
    assert mean([reading.velocity(10.0)[1] for reading in receiver.received(sent)[1:]]) == pytest.approx(0.2, abs=0.01)
    # A sample without quality, or a gap, drops what was carried: it belonged to a motion that is no longer followed.
    messages = fo.OpticalFlowMessages(FOCAL)
    first = [messages.fields(exact_sample(index, 0.2, 10.0, right=0.2), SENT_FROM_NS + index * 50_000_000)["flow"][0] for index in range(2)]
    assert first == [0.0, 0.0]  # the first has no quality; the second is 0.4 of a count, and carries it
    messages.fields(fo.FlowSample(2, 0.2, 0, "no texture in the picture (a bare surface)", height_m=10.0), SENT_FROM_NS + 2 * 50_000_000)
    assert [messages.fields(exact_sample(index, 0.2, 10.0, right=0.2), SENT_FROM_NS + index * 50_000_000)["flow"][0] for index in (3, 4)] == [0.0, -1.0]  # 0.4 again, not 0.8


def test_the_message_is_the_same_however_the_camera_is_mounted_and_its_other_fields_are_in_the_frame_mavros_turns_them_from():
    nose_up = exact_sample(1, 0.2, 10.0, forward=1.0, right=0.5, roll_rate=0.1, pitch_rate=-0.2)
    sx, sy = nose_up.shift_px
    rx, ry = nose_up.rotation_px
    same = None
    for mount, shift, rotation in ((fo.NOSE_UP_MOUNT, (sx, sy), (rx, ry)), (TAIL_UP_MOUNT, (-sx, -sy), (-rx, -ry)), (LEFT_UP_MOUNT, (-sy, sx), (-ry, rx))):
        sample = fo.FlowSample(1, 0.2, 200, "", shift, rotation, 1.0, 0.5, 1.0, -0.5, 10.0, 0)
        messages = fo.OpticalFlowMessages(FOCAL, mount)
        messages.fields(sample, SENT_FROM_NS)
        fields = messages.fields(sample, SENT_FROM_NS + 50_000_000)
        assert same is None or (fields.keys() == same.keys() and all(fields[key] == pytest.approx(same[key]) for key in same))  # field by field: pytest's approx takes no tuples inside a dictionary
        same = fields
        assert fo.flow_rate_body(sample, FOCAL, mount) == pytest.approx((0.1 - 0.5 / 10.0, -(-0.2 + 1.0 / 10.0)))  # about forward: roll less right over height; about left: minus (pitch plus forward over height)
    assert same["flow_rate"] == pytest.approx((0.05, 0.1)) and same["flow"] == (1.0, 2.0)  # 0.05 and 0.1 rad/s over 0.05 s; MAVROS turns y over
    assert same["flow_comp_m"] == (1.0, -0.5) and same["quality"] == 200 and same["ground_distance"] == 10.0  # forward and left, the turning taken out
    assert all(float(value).is_integer() for value in same["flow"])  # whole numbers, so that MAVROS's cut to int16 changes nothing
    none = fo.OpticalFlowMessages(FOCAL)
    none.fields(nose_up, SENT_FROM_NS)
    assert none.fields(fo.FlowSample(1, 0.133, 0, "no texture in the picture (a bare surface)", height_m=7.0), SENT_FROM_NS + 50_000_000) == {
        "flow": (0.0, 0.0), "flow_comp_m": (0.0, 0.0), "flow_rate": (0.0, 0.0), "quality": 0, "ground_distance": 7.0}  # fmt: skip
    assert fo.FLAG == "flow_odometry" and (fo.WIDTH, fo.HEIGHT, fo.FRAMES_APART) == (320, 200, 4)


def test_a_flow_no_int16_holds_is_held_at_the_fields_end_and_never_left_to_mavros():
    messages = fo.OpticalFlowMessages(FOCAL)
    messages.fields(exact_sample(1, 0.2, 10.0), SENT_FROM_NS)
    wild = messages.fields(fo.FlowSample(2, 0.2, 200, "", (1.0e9, -1.0e9), (0.0, 0.0), 0.0, 0.0, 0.0, 0.0, 10.0, 0), SENT_FROM_NS + 50_000_000)
    assert wild["flow"] == (32767.0, 32767.0) and receiver.through_mavros(as_message(wild)) == {"flow_x": 32767, "flow_y": -32767, "quality": 200}
    assert messages.fields(exact_sample(3, 0.2, 10.0), SENT_FROM_NS + 100_000_000)["flow"] == (0.0, 0.0)  # and nothing of it is carried
    broken = messages.fields(fo.FlowSample(4, 0.2, 200, "", (float("nan"), 0.0), (0.0, 0.0), 0.0, 0.0, 0.0, 0.0, 10.0, 0), SENT_FROM_NS + 150_000_000)
    assert broken["quality"] == 0 and broken["flow"] == (0.0, 0.0)


def test_the_mount_says_how_the_picture_sits_on_the_vehicle_for_the_velocity_and_for_the_turning_taken_out():
    """The flight-safety review: a camera with its picture's top to the tail had its velocity flipped after the turning was taken out the nose-up way, which doubled the turning instead."""
    field = ground()
    pitch = [0.004 * index for index in range(10)]
    # The vehicle flies forward 1.5 px a frame and pitches nose up. Nose-up camera: the content moves towards the tail, +y, for both.
    nose_up = [view(field, dy=1.5 * index + FOCAL * pitch[index]) for index in range(10)]
    # The same flight seen by a camera turned half round: every shift in the picture is the other way.
    tail_up = [view(field, dy=-(1.5 * index + FOCAL * pitch[index])) for index in range(10)]
    attitudes = [fo.Attitude(0.0, angle, 0.0) for angle in pitch]
    expected = 1.5 * 4 * 10.0 / (FOCAL * 4 / 30.0)

    def flown(frames, mount):
        odometry = fo.FlowOdometry(FOCAL, body_from_optical=mount)
        for index, frame in enumerate(frames):
            sample = odometry.add(frame, int(index / 30.0 * 1e9) + 1, attitudes[index], 10.0)
        return sample

    usual, turned = flown(nose_up, fo.NOSE_UP_MOUNT), flown(tail_up, TAIL_UP_MOUNT)
    for sample in (usual, turned):
        assert sample.forward_mps == pytest.approx(expected, abs=0.12) and abs(sample.right_mps) < 0.1, sample
    assert turned.rotation_px[1] == pytest.approx(-usual.rotation_px[1], abs=1e-6)  # the turning's shift is the other way in the turned picture, and is taken out of it there
    # Had the turning been taken out the nose-up way and the result flipped, the pitching would have been doubled, not removed.
    wrong = fo.velocity(turned.shift_px, usual.rotation_px, 10.0, FOCAL, turned.dt_s)[0] * -1.0
    assert abs(wrong - expected) > 1.0
    # A quarter turn: the picture's x is the vehicle's front. Content moving -x in that picture is the vehicle going forward.
    # (the same pitching flight in that picture: nose up moves the content to the tail, which is -x there, and so does flying forward)
    quarter = flown([view(field, dx=-(1.5 * index + FOCAL * pitch[index])) for index in range(10)], LEFT_UP_MOUNT)
    assert quarter.forward_mps == pytest.approx(expected, abs=0.12) and abs(quarter.right_mps) < 0.1
    assert fo.rotation_shift_px(fo.Attitude(0, 0, 0), fo.Attitude(0.0, 0.01, 0.0), FOCAL, LEFT_UP_MOUNT) == pytest.approx((-FOCAL * 0.01, 0.0), abs=1e-9)  # nose up: the content moves to the tail, which is -x there
    # A camera that does not look straight down is not a flow camera here.
    with pytest.raises(ValueError, match="must look straight down"):
        fo.FlowOdometry(FOCAL, body_from_optical=((0.0, 0.0, 1.0), (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0)))  # looking forward
    assert fo.check_mount(fo.NOSE_UP_MOUNT) == fo.NOSE_UP_MOUNT


def test_a_sample_scaled_by_a_height_that_is_not_the_rangefinders_has_its_quality_held_down():
    field = ground()
    sample = fed([view(field, dx=-1.0 * index, dy=1.5 * index) for index in range(10)])[-1]
    assert fo.with_height_source(sample, "rangefinder") is sample
    above = fo.with_height_source(sample, "baro")
    assert above.quality == min(sample.quality, fo.BARO_MAX_QUALITY) == 127 and above.forward_mps == sample.forward_mps
    nothing = fo.FlowSample(1, 0.1, 0, "no texture in the picture (a bare surface)")
    assert fo.with_height_source(nothing, "baro") is nothing
    # The quaternion rule: about the body's left, backwards, is nose up; about the nose is right side down.
    assert fo.attitude_from_quaternion((0.0, math.sin(-0.05), 0.0, math.cos(-0.05))).pitch_rad == pytest.approx(0.1)
    assert fo.attitude_from_quaternion((math.sin(0.05), 0.0, 0.0, math.cos(0.05))).roll_rad == pytest.approx(0.1)
