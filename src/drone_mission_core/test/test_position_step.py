"""The position step follower (position_step.py): the local frame's own steps, told from the vehicle's movement.

The three shapes are EKF3's, from the flight logs of 26 December 2026 (docs/results/2026-12-26-ekf3-gates.md,
"Recovery on EKF3"): how far the reported position stood from where the vehicle was, sample by sample.
"""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from drone_mission_core import position_step as ps  # noqa: E402
from drone_mission_core.estimator_feed import PositionResetDetector  # noqa: E402
from drone_mission_core.features import FLAG_REQUIRES  # noqa: E402

S = 1_000_000_000
STEP_AT_S = 2.0


def shape_a(t):
    """10 m north in one sample; back in one sample 60 s later (log 96)."""
    return (0.0, 10.0) if STEP_AT_S <= t < STEP_AT_S + 60.0 else (0.0, 0.0)


def shape_b(t):
    """5 m north in one sample; back in one sample 0.2 s later."""
    return (0.0, 5.0) if STEP_AT_S <= t < STEP_AT_S + 0.2 else (0.0, 0.0)


SLIDE = [(0.0, 4.98), (0.1, 4.98), (0.2, 4.05), (0.3, 2.62), (0.4, 1.65), (0.5, 0.99), (0.6, 0.53), (0.7, 0.20), (0.8, 0.01), (0.9, -0.14), (1.0, -0.24), (1.1, -0.31), (1.2, -0.35), (1.3, -0.37)]  # fmt: skip


def shape_c(t):
    """5 m north in one sample, then a slide back over about 0.8 s that ends 0.37 m past where it began (logs 72 and 74)."""
    since = t - STEP_AT_S
    if since < 0.0:
        return (0.0, 0.0)
    for (t0, a), (t1, b) in zip(SLIDE, SLIDE[1:]):
        if since < t1:
            return (0.0, a + (b - a) * (since - t0) / (t1 - t0))
    return (0.0, SLIDE[-1][1])


def poses(rate_hz, seconds, offset, velocity=lambda t: (0.0, 0.0), start=(3.0, -7.0)):
    """(stamp_ns, reported position, reported velocity) at a rate: the vehicle moves by its velocity, and the frame by `offset`."""
    east, north = start
    out, before = [], 0.0
    for index in range(int(seconds * rate_hz) + 1):
        stamp_ns = int(round(index * S / rate_hz))
        t = stamp_ns / S
        ve, vn = velocity(t)
        if index:
            pe, pn = velocity(before)
            east += 0.5 * (ve + pe) * (t - before)
            north += 0.5 * (vn + pn) * (t - before)
        before = t
        de, dn = offset(t)
        out.append((stamp_ns, (east + de, north + dn), (ve, vn)))
    return out


def follow(samples, follower=None, velocity_of=lambda stamp_ns, velocity: velocity):
    """Feed a stream as the guard does: each pair against the mean of the velocities at its two ends."""
    follower = follower or ps.StepFollower()
    history, previous = [], None
    for stamp_ns, position, velocity in samples:
        velocity = velocity_of(stamp_ns, velocity)
        between = velocity if previous is None or velocity is None else tuple(0.5 * (a + b) for a, b in zip(previous, velocity))
        follower.add(stamp_ns, position, between)
        previous = velocity
        history.append((stamp_ns, follower.state(stamp_ns)))
    return follower, history


def speeds(speed_mps):
    return lambda t: (0.6 * speed_mps, 0.8 * speed_mps)  # a steady course to the north-east


@pytest.mark.parametrize("rate_hz", [30.0, 10.0])
@pytest.mark.parametrize("speed_mps", [0.0, 1.0, 4.0])
def test_a_ten_metre_step_is_followed_whole_and_given_back_when_it_goes_back(rate_hz, speed_mps):
    follower, history = follow(poses(rate_hz, 70.0, shape_a, speeds(speed_mps)))
    at = {round(stamp_ns / S, 3): state for stamp_ns, state in history}
    assert at[1.9].shift == (0.0, 0.0) and not at[1.9].following and at[1.9].steps == 0
    stepped = at[2.0]
    assert stepped.following and stepped.hold and stepped.steps == 1
    assert stepped.shift == pytest.approx((0.0, 10.0), abs=0.02)  # followed in the sample it came
    held = at[30.0]
    assert held.shift == pytest.approx((0.0, 10.0), abs=0.02) and not held.following and not held.hold
    back = at[69.0]
    assert back.shift == pytest.approx((0.0, 0.0), abs=0.03) and back.steps == 2 and not back.lost


@pytest.mark.parametrize("rate_hz", [30.0, 10.0])
@pytest.mark.parametrize("speed_mps", [0.0, 1.0, 4.0])
def test_a_step_that_goes_back_a_fifth_of_a_second_later_leaves_no_shift(rate_hz, speed_mps):
    follower, history = follow(poses(rate_hz, 6.0, shape_b, speeds(speed_mps)))
    at = {round(stamp_ns / S, 3): state for stamp_ns, state in history}
    assert at[2.1].shift == pytest.approx((0.0, 5.0), abs=0.02) and at[2.1].following
    assert at[2.3].shift == pytest.approx((0.0, 0.0), abs=0.02)
    assert history[-1][1].shift == pytest.approx((0.0, 0.0), abs=0.02) and history[-1][1].steps == 1 and not history[-1][1].following


@pytest.mark.parametrize("rate_hz", [30.0, 10.0])
@pytest.mark.parametrize("speed_mps", [0.0, 1.0, 4.0])
def test_a_step_that_slides_back_is_followed_all_the_way_back(rate_hz, speed_mps):
    samples = poses(rate_hz, 8.0, shape_c, speeds(speed_mps))
    follower, history = follow(samples)
    for stamp_ns, state in history:
        # At every sample the shift followed is where the frame is: nothing of the slide is kept.
        assert state.shift == pytest.approx(shape_c(stamp_ns / S), abs=0.03), stamp_ns / S
    last = history[-1][1]
    assert last.shift == pytest.approx((0.0, -0.37), abs=0.03) and last.steps == 1 and not last.following and not last.lost


def test_the_trap_the_pair_detector_keeps_the_five_metres_of_a_slide_at_thirty_hertz():
    """Why the guard is not built on PositionResetDetector alone: every pair of the slide is under its 0.5 m at 30 Hz."""
    detector, kept = PositionResetDetector(), [0.0, 0.0]
    for stamp_ns, position, velocity in poses(30.0, 8.0, shape_c):
        step = detector.add(stamp_ns, position, velocity)
        if step is not None:
            kept = [kept[0] + step[0], kept[1] + step[1]]
    assert kept[1] == pytest.approx(4.98, abs=0.02)  # where the frame ends 0.37 m the other way


def test_following_lasts_until_the_frame_has_kept_to_one_place_for_a_second_and_the_hold_a_second_longer():
    follower, history = follow(poses(30.0, 8.0, shape_a))
    following = [stamp_ns / S for stamp_ns, state in history if state.following]
    holding = [stamp_ns / S for stamp_ns, state in history if state.hold]
    assert following[0] == pytest.approx(STEP_AT_S, abs=0.04)
    assert following[-1] - following[0] == pytest.approx(ps.SETTLE_WINDOW_S, abs=0.07)
    assert holding[-1] - following[-1] == pytest.approx(ps.HOLD_AFTER_S, abs=0.07)
    # The slide is followed for as long as it moves: the 1.3 s of it and the second of rest after.
    _follower, sliding = follow(poses(30.0, 8.0, shape_c))
    slid = [stamp_ns / S for stamp_ns, state in sliding if state.following]
    assert 1.8 <= slid[-1] - slid[0] <= 2.4
    assert follower.last_step.shift == pytest.approx((0.0, 10.0), abs=0.02) and follower.last_step.settled_ns is not None


def test_the_second_after_a_step_holds_for_a_pose_stamped_a_little_ahead_of_the_clock_it_is_asked_with():
    follower, history = follow(poses(30.0, 8.0, shape_a))
    settled_ns = follower.last_step.settled_ns
    assert follower.state(settled_ns - S // 20).hold and follower.state(settled_ns).hold  # asked 50 ms "before" the pose that settled it
    assert follower.state(settled_ns + int(0.9 * S)).hold and not follower.state(settled_ns + int(1.1 * S)).hold


def test_nothing_is_followed_before_the_vehicle_is_armed_and_the_first_pose_after_is_paired_with_none_before():
    from drone_mission_core.pose_buffer import PoseBuffer

    buffer, armed = PoseBuffer(), [False]
    guard = ps.PositionStepGuard(buffer.velocity_at, lambda: armed[0])
    for stamp_ns, position, velocity in poses(30.0, 8.0, shape_a):  # on the ground: the estimator's place moves 10 m at 2 s
        armed[0] = stamp_ns >= 4 * S
        buffer.add_pose(stamp_ns, (position[0], position[1], 0.0), (0.0, 0.0, 0.0, 1.0))
        buffer.add_velocity(stamp_ns, (velocity[0], velocity[1], 0.0))
        guard.on_pose(stamp_ns, position)
    assert guard.state(8 * S) == ps.StepState()  # nothing followed, nothing held for, nothing lost
    # Armed, the same step is followed.
    buffer = PoseBuffer()
    guard = ps.PositionStepGuard(buffer.velocity_at, lambda: True)
    for stamp_ns, position, velocity in poses(30.0, 8.0, shape_a):
        buffer.add_pose(stamp_ns, (position[0], position[1], 0.0), (0.0, 0.0, 0.0, 1.0))
        buffer.add_velocity(stamp_ns, (velocity[0], velocity[1], 0.0))
        guard.on_pose(stamp_ns, position)
    assert guard.state(8 * S).shift == pytest.approx((0.0, 10.0), abs=0.02)


def test_a_disarm_while_a_step_is_followed_ends_the_following_and_the_hold_and_arming_again_starts_clean():
    from drone_mission_core.pose_buffer import PoseBuffer

    buffer, armed = PoseBuffer(), [True]
    guard = ps.PositionStepGuard(buffer.velocity_at, lambda: armed[0])
    held_at = None
    for stamp_ns, position, velocity in poses(30.0, 12.0, shape_c):
        armed[0] = not 2.4 * S <= stamp_ns < 9 * S  # touched down and disarmed 0.4 s into the slide; armed again at 9 s
        buffer.add_pose(stamp_ns, (position[0], position[1], 0.0), (0.0, 0.0, 0.0, 1.0))
        buffer.add_velocity(stamp_ns, (velocity[0], velocity[1], 0.0))
        guard.on_pose(stamp_ns, position)
        state = guard.state(stamp_ns)
        if state.hold:
            held_at = stamp_ns
        assert not state.lost
    assert 2.3 * S <= held_at < 2.4 * S + S // 30  # held until the disarm, and not a pose longer
    assert guard.state(12 * S).steps == 1 and not guard.state(12 * S).following and not guard.state(12 * S).hold


def test_a_hard_manoeuvre_and_a_gust_are_not_steps():
    def manoeuvre(t):  # 6 m/s^2 back and forth, to 9 m/s: harder than the vehicle flies
        return (9.0 * math.sin(0.66 * t), 9.0 * math.cos(0.66 * t))

    def gust(t):  # pushed 3 m/s sideways within 0.3 s, and stopped again
        push = max(0.0, min(1.0, (t - 2.0) / 0.3)) - max(0.0, min(1.0, (t - 3.0) / 0.3))
        return (3.0 * push, -1.0 * push)

    for rate_hz in (30.0, 10.0):
        for velocity in (manoeuvre, gust):
            samples = poses(rate_hz, 20.0, lambda t: (0.0, 0.0), velocity)
            # The reported velocity is 40 ms behind the position, as a filter's may be.
            late = {stamp_ns: velocity(max(0.0, stamp_ns / S - 0.04)) for stamp_ns, _position, _velocity in samples}
            follower, history = follow(samples, velocity_of=lambda stamp_ns, _velocity: late[stamp_ns])
            assert all(state.shift == (0.0, 0.0) and not state.hold and not state.lost for _stamp, state in history)
            assert follower.state(history[-1][0]).steps == 0


def test_a_velocity_that_is_a_little_off_for_a_minute_moves_nothing_while_no_step_is_followed():
    """Position and velocity disagree by a few centimetres a second in every flight log: that is followed only inside a step."""
    samples = poses(30.0, 60.0, lambda t: (0.07 * t, 0.0))  # the frame creeps 0.07 m/s: 4 m in the minute
    follower, history = follow(samples)
    assert history[-1][1].shift == (0.0, 0.0) and history[-1][1].steps == 0


def test_a_step_with_no_velocity_cannot_be_followed():
    follower, history = follow(poses(30.0, 4.0, shape_a), velocity_of=lambda stamp_ns, velocity: None)
    assert history[-1][1].lost and "velocity" in history[-1][1].lost
    assert not history[-1][1].hold  # not held for: it is no position, by the mission's rules for that
    before = [state for stamp_ns, state in history if stamp_ns / S < STEP_AT_S]
    assert not any(state.lost for state in before)  # with no velocity and no step nothing is wrong
    # The velocity goes while the step is being followed: the same.
    follower, history = follow(poses(30.0, 4.0, shape_c), velocity_of=lambda stamp_ns, velocity: velocity if stamp_ns / S < STEP_AT_S + 0.3 else None)
    assert history[-1][1].lost and "velocity" in history[-1][1].lost


def test_a_step_across_a_gap_in_the_poses_cannot_be_followed_and_a_gap_alone_is_nothing():
    whole = poses(30.0, 6.0, shape_a, speeds(2.0))
    gapped = [sample for sample in whole if not 1.8 < sample[0] / S < 2.3]  # half a second of poses lost, the step inside it
    follower, history = follow(gapped)
    assert history[-1][1].lost and "gap" in history[-1][1].lost
    clean = [sample for sample in poses(30.0, 6.0, lambda t: (0.0, 0.0), speeds(4.0)) if not 1.8 < sample[0] / S < 2.3]
    follower, history = follow(clean)
    assert not history[-1][1].lost and history[-1][1].shift == (0.0, 0.0) and history[-1][1].steps == 0
    # A gap while a step is being followed: what the frame did in it is not known.
    sliding = [sample for sample in poses(30.0, 6.0, shape_c) if not 2.25 < sample[0] / S < 2.6]
    follower, history = follow(sliding)
    assert history[-1][1].lost and "gap" in history[-1][1].lost


def test_a_net_shift_over_twenty_five_metres_cannot_be_followed():
    def far(t):
        return (0.0, 26.0) if t >= STEP_AT_S else (0.0, 0.0)

    follower, history = follow(poses(30.0, 4.0, far))
    assert history[-1][1].lost and "25" in history[-1][1].lost

    def twice(t):  # 15 m, and 15 m more a few seconds later: each under the limit, the two together over it
        return (15.0 * (t >= STEP_AT_S) + 15.0 * (t >= STEP_AT_S + 4.0), 0.0)

    follower, history = follow(poses(30.0, 9.0, twice))
    at = {round(stamp_ns / S, 2): state for stamp_ns, state in history}
    assert not at[5.5].lost and not at[5.5].following and at[5.5].shift == pytest.approx((15.0, 0.0), abs=0.02)
    assert history[-1][1].lost


def test_a_frame_that_goes_on_stepping_about_cannot_be_followed_and_one_that_only_creeps_is_followed_no_further():
    def restless(t):  # a step, and then the frame goes on moving 1 m/s for good
        return (0.0, 0.0) if t < STEP_AT_S else (5.0 + 1.0 * (t - STEP_AT_S), 0.0)

    follower, history = follow(poses(30.0, 20.0, restless))
    lost_at = next(stamp_ns / S for stamp_ns, state in history if state.lost)
    assert lost_at == pytest.approx(STEP_AT_S + ps.FOLLOW_LIMIT_S, abs=0.1)

    def creeping(t):  # a step, and then 0.2 m/s for good: a slow drift, which is not a step
        return (0.0, 0.0) if t < STEP_AT_S else (5.0 + 0.2 * (t - STEP_AT_S), 0.0)

    follower, history = follow(poses(30.0, 20.0, creeping))
    assert not history[-1][1].lost and not history[-1][1].following and history[-1][1].steps == 1
    following = [stamp_ns / S for stamp_ns, state in history if state.following]
    assert following[-1] - following[0] == pytest.approx(ps.FOLLOW_LIMIT_S, abs=0.1)
    assert history[-1][1].shift == pytest.approx((5.0 + 0.2 * ps.FOLLOW_LIMIT_S, 0.0), abs=0.05)  # followed to there, and no further


def test_once_lost_the_follower_stays_lost_and_the_shift_stands():
    follower, history = follow(poses(30.0, 4.0, shape_a), velocity_of=lambda stamp_ns, velocity: None)
    shift = history[-1][1].shift
    follower.add(5 * S, (0.0, 0.0), (0.0, 0.0))
    follower.add(5 * S + S // 30, (40.0, 0.0), (0.0, 0.0))
    assert follower.state(6 * S).lost and follower.state(6 * S).shift == shift


def test_a_repeated_or_earlier_stamp_is_not_a_pose_and_a_clock_that_steps_back_starts_the_pairs_again():
    follower = ps.StepFollower()
    assert follower.add(S, (0.0, 0.0), (0.0, 0.0)) is None
    assert follower.add(S, (9.0, 0.0), (0.0, 0.0)) is None  # the same stamp again
    assert follower.add(S - S // 100, (9.0, 0.0), (0.0, 0.0)) is None  # a little out of order
    assert follower.state(S).steps == 0 and follower.last_stamp_ns == S
    for index in range(4):  # the clock has gone back ten seconds, for good
        follower.add(S - 10 * S + index * (S // 30), (0.0, 0.0), (0.0, 0.0))
    assert follower.last_stamp_ns < S and follower.state(follower.last_stamp_ns).steps == 0 and not follower.state(0).lost


def test_the_guard_feeds_the_follower_from_the_pose_history_and_tells_its_listeners_each_shift():
    from drone_mission_core.pose_buffer import PoseBuffer

    buffer, heard = PoseBuffer(), []
    guard = ps.PositionStepGuard(buffer.velocity_at)
    guard.listen(lambda before_ns, after_ns, step: heard.append((before_ns, after_ns, step)))
    for stamp_ns, position, velocity in poses(30.0, 6.0, shape_c, speeds(1.0)):
        buffer.add_pose(stamp_ns, (position[0], position[1], 5.0), (0.0, 0.0, 0.0, 1.0))
        buffer.add_velocity(stamp_ns, (velocity[0], velocity[1], 0.0))
        guard.on_pose(stamp_ns, position)
        guard.on_pose(stamp_ns, position)  # given twice (the mission's tick and the subscription): counted once
    state = guard.state(6 * S)
    assert state.shift == pytest.approx((0.0, -0.37), abs=0.03) and state.steps == 1
    assert sum(step[1] for _before, _after, step in heard) == pytest.approx(state.shift[1], abs=1.0e-9)  # the listeners were told all of it
    assert all(after_ns > before_ns for before_ns, after_ns, _step in heard) and len(heard) > 20
    # A listener that fails does not stop the following, and the guard says so.
    guard.listen(lambda *_: 1 / 0)
    last_ns, (east, north) = stamp_ns, position
    for index, north_now in enumerate((north, north + 8.0), start=1):  # the vehicle stops, and the frame steps 8 m
        at_ns = last_ns + index * (S // 30)
        buffer.add_pose(at_ns, (east, north_now, 5.0), (0.0, 0.0, 0.0, 1.0))
        buffer.add_velocity(at_ns, (0.0, 0.0, 0.0))
        guard.on_pose(at_ns, (east, north_now))
    assert guard.state(8 * S).lost and "listener" in guard.state(8 * S).lost


def test_a_lean_is_read_from_an_attitude_and_made_into_one_the_same_way():
    for east, north, yaw in ((0.0, 0.0, 0.3), (1.5, -2.0, math.pi / 2.0), (-3.0, 0.5, -2.0), (0.2, 3.5, 3.1), (2.0, 2.0, math.pi)):
        x, y, z, w = ps.lean_quaternion(east, north, yaw)
        assert x * x + y * y + z * z + w * w == pytest.approx(1.0)
        assert ps.lean_of((x, y, z, w)) == pytest.approx((east, north), abs=1.0e-9)
        heading = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))  # as the mission reads a pose's heading
        assert math.cos(heading - yaw) == pytest.approx(1.0, abs=0.02)
    assert ps.lean_of((0.0, 0.0, 0.0, 1.0)) == (0.0, 0.0)
    # Pitched 10 degrees nose down, heading east (a rotation about the body's left axis, north): it accelerates east.
    east, north = ps.lean_of((0.0, math.sin(math.radians(5.0)), 0.0, math.cos(math.radians(5.0))))
    assert east == pytest.approx(9.80665 * math.tan(math.radians(10.0))) and north == pytest.approx(0.0, abs=1.0e-9)
    assert ps.lean_of((1.0, 0.0, 0.0, 0.0)) is None and ps.lean_of((0.0, 0.0, 0.0, 0.0)) is None and ps.lean_of("level") is None


def test_the_flag_is_the_recovery_missions_own():
    assert ps.FLAG == "position_step_guard" and FLAG_REQUIRES[ps.FLAG] == ("package_recovery",)
    assert ps.START_M == 0.5 and ps.MAX_NET_SHIFT_M == 25.0 and ps.HOLD_AFTER_S == 1.0
