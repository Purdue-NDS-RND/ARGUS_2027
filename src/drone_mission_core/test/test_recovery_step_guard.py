"""The recovery flight with the position step guard on (flag position_step_guard): the local frame steps under it.

The world is test_recovery_flight's, with a local frame that can move: the vehicle, the bucket and the takeoff point
stay where they are, and everything the flight is told (its position, the track, a fix) and everything it commands
is in the frame as it stands. The frame's moves go through the real follower (position_step.StepFollower), as the
executor's guard gives them to the mission.
"""

import dataclasses
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import test_recovery_flight as flight_tests  # noqa: E402
from drone_mission_core import position_step as ps  # noqa: E402
from drone_mission_core import recovery_flight as rf  # noqa: E402
from drone_mission_core import recovery_return as rr  # noqa: E402
from test_position_step import shape_c as _slide  # noqa: E402
from test_position_step import STEP_AT_S  # noqa: E402

S = 1_000_000_000


def stays(since):
    """10 m north in one sample, for good."""
    return (0.0, 10.0) if since >= 0.0 else (0.0, 0.0)


def slides(since):
    """5 m north in one sample, then the slide back to 0.37 m past where it began."""
    return _slide(since + STEP_AT_S)


def comes_back(since):
    """10 m north in one sample, and back in one sample 20 s later."""
    return (0.0, 10.0) if 0.0 <= since < 20.0 else (0.0, 0.0)


SHORT = (rf.ACQUIRE, rf.LOST_TARGET, rf.CARRYING_FAULT)  # states the test world is in for a tick or two: the step comes on the first


class SteppedWorld(flight_tests.World):
    def __init__(self, step_in=None, shape=stays, delay_s=None, followed=True, velocity=True, heals=False, place_after_s=0.0, home_fix=None, **world):
        super().__init__(**world)
        self.leans = True  # the vehicle's lean and velocity are given, for the hold
        self.place_after_s, self.home_fix = place_after_s, home_fix  # the pickup cannot be placed before then; a homing fix, as test_recovery_flight.seen_within makes one
        delay_s = (0.0 if step_in in SHORT else 0.3) if delay_s is None else delay_s
        self.step_in, self.shape, self.delay_s, self.followed, self.velocity, self.heals = step_in, shape, delay_s, followed, velocity, heals
        self.flight = None
        self.entered_s = self.stepped_s = None
        self.offset = (0.0, 0.0)  # how far the frame stands from where it began, now
        self.follower = ps.StepFollower()
        self.before = None  # the vehicle's true place at the last tick
        self.path = []  # (t, east, north, up, the mission's state, held for a step) at every tick: the vehicle's true path
        self.held = []  # the commands of the ticks held for a step
        self.state = ps.StepState()

    def step_now(self):
        self.entered_s = self.t - self.delay_s

    def readings(self):
        reading = super().readings()
        if self.entered_s is None and self.flight is not None and self.step_in is not None and self.flight.state == self.step_in:
            self.entered_s = self.t
        if self.entered_s is not None and self.t - self.entered_s >= self.delay_s:
            self.stepped_s = self.stepped_s if self.stepped_s is not None else self.t
            if self.heals:
                self.lose_below_hook_m = None  # (whatever hid the handle is gone: the next descent sees it all the way)
            self.offset = self.shape(self.t - self.stepped_s)
        true_now = (reading.e, reading.n)
        velocity = None
        if self.before is not None and self.velocity:
            velocity = ((true_now[0] - self.before[0]) / 0.05, (true_now[1] - self.before[1]) / 0.05)
        self.before = true_now
        stamp_ns = int(round(self.t * S))
        self.follower.add(stamp_ns, (true_now[0] + self.offset[0], true_now[1] + self.offset[1]), velocity)
        self.state = self.follower.state(stamp_ns)
        shift = self.state.shift

        def moved(point, by=self.offset):
            return None if point is None else (point[0] + by[0], point[1] + by[1])

        e, n = moved(true_now)
        target = reading.target if reading.target is None else dataclasses.replace(reading.target, e=reading.target.e + self.offset[0], n=reading.target.n + self.offset[1])
        home = None if self.home_fix is None or self.flight is None else self.home_fix(self.flight, self)
        reading = dataclasses.replace(
            reading, e=e, n=n, target=target, fix=self.anchor.to_global(e, n) if self.gps else None,
            lean_en=(0.0, 0.0) if self.leans else None, velocity_en=velocity if self.leans else None,
            homing=None if home is None else dataclasses.replace(home, e=home.e + self.offset[0], n=home.n + self.offset[1]),
            pickup_en=moved(reading.pickup_en, shift) if self.t - 100.0 >= self.place_after_s else None, boundary=None if reading.boundary is None else tuple(moved(corner, shift) for corner in reading.boundary),
        )  # fmt: skip
        self.reported = reading  # in the frame as it stands, before anything the guard says is put in
        if not self.followed:
            return reading  # the executor has no guard: the mission is told nothing of the frame
        step = rf.FrameStep(shift, self.state.hold and not self.state.lost, self.state.steps)
        if self.state.lost:
            return dataclasses.replace(reading, e=None, n=None, up=None, yaw_rad=None, step=step)  # (the mission's thin side: a frame not followed is no position)
        return dataclasses.replace(reading, step=step)

    def apply(self, command, dt=0.05):
        self.path.append((self.t, *self.pos, self.flight.state if self.flight is not None else "", self.state.hold))
        if self.state.hold:
            self.held.append(command)
        sent = command
        if command.frame == rf.LOCAL and command.lean is not None:
            sent = dataclasses.replace(command, frame=None)  # an attitude that holds it against no wind: the vehicle stays where it is
        elif command.frame == rf.LOCAL:
            sent = dataclasses.replace(command, e=command.e - self.offset[0], n=command.n - self.offset[1])
        elif command.frame == rf.GLOBAL:
            east, north = self.anchor.to_local(command.lat, command.lon)  # the flight controller's global position is its local one: it moved too
            lat, lon = self.anchor.to_global(east - self.offset[0], north - self.offset[1])
            sent = dataclasses.replace(command, lat=lat, lon=lon)
        super().apply(sent, dt)
        self.commands[-1] = command  # (what the flight commanded, not what the frame made of it)

    def moved_after_the_step(self, seconds=3.0):
        """How far the vehicle itself went, over the ground, from where it was at the step, in the seconds after it."""
        at = next(point for point in self.path if point[0] >= self.stepped_s - 1.0e-9)
        return max(math.hypot(point[1] - at[1], point[2] - at[2]) for point in self.path if at[0] <= point[0] <= at[0] + seconds)


def stepped(step_in, guard=True, plan=None, **world):
    flight = rf.RecoveryFlight(flight_tests.plan(position_step_guard=guard, **(plan or {})))
    world = SteppedWorld(step_in=step_in, **world)
    world.flight = flight
    return flight, world


def fly(flight, world, seconds=900.0, until=None):
    return flight_tests.fly(flight, world, seconds, until)


# Every state of the mission the usual flight passes through with setpoints of its own, and what puts it in the others.
ON_THE_WAY = [rf.TRANSIT, rf.ACQUIRE, rf.APPROACH, rf.CENTRE, rf.CONE_DESCENT, rf.ENGAGE, rf.LIFT, rf.VERIFY_ATTACH, rf.CLIMB, rf.RETURN, rf.SET_DOWN, rf.CLEAR]
SIDE = {
    rf.CHECKS: dict(place_after_s=3.0),  # the pickup cannot be placed for the first three seconds: the takeoff's place is taken, and the checks wait
    rf.SEARCH: dict(pickup=(52.0, 30.0)),  # the coordinates are 12 m off: nothing seen over them
    rf.ABORT_CLIMB: dict(grab_misses=1),  # the hook comes up empty once
    rf.LOST_TARGET: dict(lose_below_hook_m=0.8, heals=True),  # the handle is lost low down, once
}


@pytest.mark.parametrize("shape", [stays, slides, comes_back])
@pytest.mark.parametrize("state", ON_THE_WAY + list(SIDE))
def test_a_step_in_any_state_is_held_through_and_the_bucket_still_comes_down_at_the_true_takeoff(state, shape):
    world_kw = dict(SIDE.get(state, {}))
    flight, world = stepped(state, shape=shape, **world_kw)
    last = fly(flight, world)
    assert world.stepped_s is not None, "the step never came"
    assert last.status == rf.SUCCESS, (flight.state, flight.reason)
    # Over the ground: the bucket stands at the takeoff point, and the vehicle has landed two metres to the side of it.
    assert math.hypot(*world.bucket) < 0.4 and not world.attached
    assert math.hypot(world.pos[0] - 2.0, world.pos[1]) < 0.4 and world.pos[2] == 0.0
    # Through the step and the second after, the vehicle stayed where it was.
    held = [point for point in world.path if point[5]]
    assert len(held) >= 20 * (ps.SETTLE_WINDOW_S + ps.HOLD_AFTER_S) - 2
    first = held[0]
    assert max(math.hypot(point[1] - first[1], point[2] - first[2]) for point in held if point[0] - first[0] < 2.0) <= 0.05
    assert world.moved_after_the_step(1.5) <= 0.3
    # Nothing came down, nothing was said to the gripper and the state did not change while it was held.
    assert {point[4] for point in held if point[0] - first[0] < 2.0} == {state}
    assert all(command.gripper is None and command.mode is None for command in world.held)
    heights = [point[3] for point in held if point[0] - first[0] < 2.0]
    assert min(heights) >= heights[0] - 0.02
    # From the step on: no global setpoint, and a failure's abort is a landing.
    after = [command for command, point in zip(world.commands, world.path) if point[0] >= world.stepped_s]
    assert all(command.frame != rf.GLOBAL for command in after) and flight.stepped and flight.abort_mode() == rr.ABORT_LAND


@pytest.mark.parametrize("state", [rf.CENTRE, rf.VERIFY_ATTACH, rf.RETURN, rf.SET_DOWN])
def test_without_the_guard_the_same_step_takes_the_vehicle_with_it(state):
    """What the flag is for: the mission's points stay in the old coordinates, and the vehicle flies to them."""
    flight, world = stepped(state, guard=False, followed=False)
    fly(flight, world, until=lambda f, w: w.stepped_s is not None and w.t - w.stepped_s > 4.0)
    assert world.moved_after_the_step() > 5.0
    # And with the guard, in the same world, it does not.
    flight, world = stepped(state)
    fly(flight, world, until=lambda f, w: w.stepped_s is not None and w.t - w.stepped_s > 4.0)
    assert world.moved_after_the_step(1.9) <= 0.05


def test_with_the_flag_off_not_one_command_changes_whatever_the_guard_says():
    """The same flight three ways: no guard at all; the flag off and a guard's word in the readings all the same (a
    step that never moves the frame, held for, and a shift named); and the flag on with a frame that never steps."""

    def commands(flight, change=None):
        world, out, attempts = flight_tests.World(), [], {}
        for _ in range(20 * 900):
            reading = world.readings()
            command = flight.update(reading if change is None else change(reading, world))
            # (a gripper command's attempt number is counted across every flight of the process: here, the order they came in)
            out.append((flight.state, dataclasses.replace(command, attempt=attempts.setdefault(command.attempt, len(attempts)))))
            world.apply(command)
            if command.status != rf.RUNNING:
                break
        return out

    plain = commands(rf.RecoveryFlight(flight_tests.plan()))
    assert plain[-1][1].status == rf.SUCCESS and len(plain) > 2000

    def told(reading, world):
        holding = 130.0 <= world.t < 140.0 or 160.0 <= world.t < 161.0
        return dataclasses.replace(reading, step=rf.FrameStep((3.0, -4.0) if world.t >= 130.0 else (0.0, 0.0), holding, 1 if world.t >= 130.0 else 0))

    assert commands(rf.RecoveryFlight(flight_tests.plan()), told) == plain
    assert commands(rf.RecoveryFlight(flight_tests.plan(position_step_guard=False)), told) == plain
    # The flag on and no step: the same commands again (the guard does nothing until the frame moves).
    quiet = commands(rf.RecoveryFlight(flight_tests.plan(position_step_guard=True)), lambda reading, world: dataclasses.replace(reading, step=rf.FrameStep()))
    assert quiet == plain
    assert not any(command.lean is not None for _state, command in plain)
    assert rf.Plan(hook_below_m=0.5, suspension_length_m=0.3, vehicle_kg=4.0, load_kg=1.0).position_step_guard is False and rf.Readings(now_s=0.0).step is None


def test_the_plan_takes_the_flag_from_the_sequence():
    config = dict(hook_below_m=0.5, suspension_length_m=0.3, vehicle_kg=4.0, load_kg=1.0)
    from drone_mission_core.features import get_feature_flag

    assert rf.plan_from_config(config, {"position_step_guard": True}, get_feature_flag).position_step_guard is True
    assert rf.plan_from_config(config, {}, get_feature_flag).position_step_guard is False
    assert rf.STEP_FLAG == ps.FLAG


def test_while_the_frame_is_moving_fast_the_hold_is_an_attitude_and_the_point_is_given_back_once():
    """(What the attitude does to the vehicle is test_step_hold_closed_loop.py's, against a model of the flight
    controller. Here: which setpoint goes out when.)"""
    flight, world = stepped(rf.VERIFY_ATTACH, shape=slides)
    fly(flight, world, until=lambda f, w: w.stepped_s is not None and w.t - w.stepped_s > 7.0)
    held = [(point[0] - world.stepped_s, command) for command, point in zip(world.commands, world.path) if point[5]]
    assert all(command.frame == rf.LOCAL for _since, command in held)
    leaning = [since for since, command in held if command.lean is not None]
    assert leaning[0] == pytest.approx(0.0, abs=0.01)  # from the tick the step came
    assert 1.0 <= leaning[-1] <= 1.6  # through the slide (which moves fast for 1.1 s) and the 0.3 s after
    assert all(command.lean is not None for since, command in held if since <= leaning[-1])  # without a break: one stretch
    assert all(command.lean == (0.0, 0.0) for _since, command in held if command.lean is not None)  # level, as it was before the step, and still
    # After it the point, where the vehicle then is, moving with the frame: over the ground one place throughout.
    points = [(command.e - world.shape(since)[0], command.n - world.shape(since)[1]) for since, command in held if since > leaning[-1]]
    assert len(points) > 20 and max(math.hypot(point[0] - points[0][0], point[1] - points[0][1]) for point in points) <= 0.02
    # One step in one sample: the attitude for the 0.3 s the frame must be still, then the point.
    flight, world = stepped(rf.VERIFY_ATTACH, shape=stays)
    fly(flight, world, until=lambda f, w: w.stepped_s is not None and w.t - w.stepped_s > 4.0)
    kinds = [command.lean is not None for command in world.held]
    assert kinds[:6] == [True] * 6 and sum(kinds) <= 8 and not any(kinds[8:])
    # With no lean or velocity to go by: level, undamped, and the point when the frame has been still for 0.3 s.
    flight, world = stepped(rf.VERIFY_ATTACH, shape=slides)
    world.leans = False
    fly(flight, world, until=lambda f, w: w.stepped_s is not None and w.t - w.stepped_s > 4.0)
    kinds = [command.lean for command in world.held]
    assert kinds[0] == (0.0, 0.0) and all(kind == (0.0, 0.0) for kind in kinds if kind is not None)
    assert 0.05 * sum(kind is not None for kind in kinds) == pytest.approx(rf.STEP_LEAN_LIMIT_S, abs=0.11) or kinds[-1] is not None  # not given back early on a velocity that is not known


def test_an_attitude_is_never_left_standing_when_the_position_goes_in_the_middle_of_a_lean():
    """The frame is given up 0.4 s into a slide (the velocity goes): the flight has no position, and "the last setpoint
    stands" must not mean the lean. One zero velocity goes out in its place."""

    class VelocityGoes(SteppedWorld):
        def readings(self):
            if self.stepped_s is not None and self.t - self.stepped_s >= 0.4:
                self.velocity = False
            return super().readings()

    for state, ends in ((rf.CENTRE, "fails"), (rf.RETURN, "lands with the bucket")):
        flight = rf.RecoveryFlight(flight_tests.plan(position_step_guard=True))
        world = VelocityGoes(step_in=state, shape=slides)
        world.flight = flight
        last = fly(flight, world)
        assert world.state.lost and last.status == rf.FAILURE
        after = [command for command, point in zip(world.commands, world.path) if point[0] >= world.stepped_s]
        leans = [index for index, command in enumerate(after) if command.lean is not None]
        stands = [index for index, command in enumerate(after) if command.stand]
        assert leans and stands == [leans[-1] + 1], (leans[-3:], stands)  # the tick after the last lean, and only that one
        assert all(command.frame is None and command.lean is None for command in after[stands[0]:])
        assert (rf.CARRYING_FAULT in flight.transitions) == (ends == "lands with the bucket")
    # With the flag off, or when no lean was the last thing sent, nothing of the kind is ever commanded.
    flight, world = stepped(rf.CENTRE, velocity=False)
    fly(flight, world)
    assert not any(command.stand or command.lean is not None for command in world.commands)


def test_the_lean_a_hold_keeps_is_the_one_of_the_second_before_the_step_damped_and_bounded():
    flight = rf.RecoveryFlight(flight_tests.plan(position_step_guard=True))

    def reading(t, hold, shift, lean, velocity):
        return rf.Readings(now_s=t, e=shift[0], n=shift[1], up=5.0, yaw_rad=1.0, agl_m=5.0, agl_from_rangefinder=True, range_age_s=0.05,
                           step=rf.FrameStep(shift, hold, 1 if hold else 0), lean_en=lean, velocity_en=velocity)  # fmt: skip

    for tick in range(40):  # two seconds of hover: leaning (1.0, -2.0) into a wind for the last second, more before
        flight.update(reading(100.0 + tick * 0.05, False, (0.0, 0.0), (3.0, 3.0) if tick < 18 else (1.0, -2.0), (0.1, 0.0)))
    command = flight.update(reading(102.0, True, (0.0, 5.0), (0.2, 0.1), (0.0, 0.0)))  # the step: whatever the lean reads on this tick
    assert command.lean == pytest.approx((1.0, -2.0), abs=0.11)
    command = flight.update(reading(102.05, True, (0.0, 5.6), (0.0, 0.0), (0.4, -0.2)))  # drifting: damped against it
    assert command.lean == pytest.approx((1.0 - rf.STEP_DAMPING_PER_S * 0.4, -2.0 + rf.STEP_DAMPING_PER_S * 0.2), abs=0.11)
    command = flight.update(reading(102.1, True, (0.0, 6.2), (0.0, 0.0), (-9.0, 0.0)))  # an absurd velocity: the lean is bounded
    assert math.hypot(*command.lean) == pytest.approx(9.80665 * math.tan(math.radians(rf.STEP_LEAN_MAX_DEG)), abs=1.0e-6)
    assert rf.STEP_LEAN_MAX_DEG < 30.0 and rf.STEP_LEAN_LIMIT_S < 5.0
    # A step that comes at speed (every tick of the second before it over 1.5 m/s): no lean of flying is kept, the hold is level and damped.
    flight = rf.RecoveryFlight(flight_tests.plan(position_step_guard=True))
    for tick in range(40):
        flight.update(reading(100.0 + tick * 0.05, False, (0.0, 0.0), (2.5, 0.0), (4.0, 0.0)))
    command = flight.update(reading(102.0, True, (0.0, 5.0), (2.5, 0.0), (4.0, 0.0)))
    assert command.lean == pytest.approx((-9.80665 * math.tan(math.radians(rf.STEP_LEAN_MAX_DEG)), 0.0), abs=1.0e-6)  # braking, at the bound
    # A step that comes as the vehicle speeds up or brakes (one tick of the second before it 0.6 m/s from the rest, or over
    # 1.5 m/s): the lean of that second is not the lean of standing still. It is not kept, and the hold is level.
    for unsteady in ((0.6, 0.0), (9.0, 0.0)):
        flight = rf.RecoveryFlight(flight_tests.plan(position_step_guard=True))
        for tick in range(40):
            flight.update(reading(100.0 + tick * 0.05, False, (0.0, 0.0), (1.0, -2.0), unsteady if tick == 30 else (0.0, 0.0)))
        command = flight.update(reading(102.0, True, (0.0, 5.0), (0.2, 0.1), (0.0, 0.0)))
        assert command.lean == pytest.approx((0.0, 0.0), abs=1.0e-9)


def test_a_states_time_limit_does_not_run_out_for_the_time_held_and_the_budget_still_does():
    def again_and_again(since):  # 5 m there and back every 1.5 s, for 30 s: held throughout
        return (0.0, 5.0 if since >= 0.0 and int(since / 1.5) % 2 == 0 and since < 30.0 else 0.0)

    flight, world = stepped(rf.VERIFY_ATTACH, shape=again_and_again)  # VERIFY_ATTACH may last 15 s
    last = fly(flight, world)
    held = [point for point in world.path if point[5]]
    assert held[-1][0] - held[0][0] > 30.0 and {point[4] for point in held} == {rf.VERIFY_ATTACH}
    assert last.status == rf.SUCCESS and math.hypot(*world.bucket) < 0.4 and rf.CARRYING_FAULT not in flight.transitions
    assert flight.held_s == pytest.approx(held[-1][0] - held[0][0], abs=0.35)  # (less the HOLD_GAP_S the clock moves on by)
    # The budget is the mission's whole time, held or not: 30 s held in TRANSIT, of a budget of 20 s.
    flight, world = stepped(rf.TRANSIT, shape=again_and_again, plan=dict(time_budget_s=20.0))
    last = fly(flight, world)
    assert last.status == rf.FAILURE and "time budget" in last.reason
    assert world.t - world.stepped_s >= 30.0  # it failed once the hold let it, not during it


def test_a_frame_that_never_stops_stepping_is_held_for_a_minute_and_then_is_no_position():
    def for_ever(since):
        return (0.0, 5.0 if since >= 0.0 and int(since / 1.5) % 2 == 0 else 0.0)

    flight, world = stepped(rf.CLIMB, shape=for_ever)
    last = fly(flight, world)
    assert rf.CARRYING_FAULT in flight.transitions and last.status == rf.FAILURE and "no position" in last.reason  # the bucket is on: landed with
    assert world.attached and world.modes == [rf.LAND]
    assert rf.STEP_HOLD_LIMIT_S - rf.HOLD_GAP_S <= flight.held_s <= rf.STEP_HOLD_LIMIT_S + 0.2


@pytest.mark.parametrize("state, ends", [(rf.TRANSIT, "fails"), (rf.CENTRE, "fails"), (rf.CLIMB, "lands with the bucket"), (rf.RETURN, "lands with the bucket")])
def test_a_step_that_cannot_be_followed_is_no_position_by_the_missions_own_rules(state, ends):
    flight, world = stepped(state, velocity=False)  # a step with no velocity to hold it against
    last = fly(flight, world)
    assert world.state.lost and last.status == rf.FAILURE and "no position" in last.reason
    assert flight.abort_mode() == rr.ABORT_LAND
    after = [command for command, point in zip(world.commands, world.path) if point[0] >= world.stepped_s]
    assert all(command.frame is None for command in after)  # the last setpoint stands; nothing new is commanded into a frame that is not known
    if ends == "fails":
        assert world.t - world.stepped_s == pytest.approx(rf.NO_POSITION_S, abs=0.2) and world.modes == []
    else:
        assert rf.CARRYING_FAULT in flight.transitions and world.modes == [rf.LAND] and world.attached and not world.opens


def test_the_flight_controllers_own_landing_is_not_commanded_over_and_the_step_is_still_latched():
    # A release that is refused: the mission lands with the bucket (CARRYING_FAULT). The frame steps during that landing.
    flight, world = stepped(rf.CARRYING_FAULT, open_result=4)
    last = fly(flight, world)
    assert world.stepped_s is not None and last.status == rf.FAILURE and "landed with the bucket" in last.reason
    assert all(command.frame is None and command.gripper is None for command in world.held)
    # A landing that was not taken goes on being asked for through the hold: the vehicle is not left in GUIDED with nothing commanded.
    flight, world = stepped(rf.CARRYING_FAULT, open_result=4, land_refusals=2)
    last = fly(flight, world)
    assert last.status == rf.FAILURE and "landed with the bucket" in last.reason
    assert sum(command.mode == rf.LAND for command in world.held) >= 1 and not flight.held_s  # asked again while held, on the running clock
    assert all(command.frame is None and command.gripper is None for command in world.held)
    assert flight.stepped and flight.abort_mode() == rr.ABORT_LAND
    # The landing beside the bucket at the end, likewise.
    flight, world = stepped(rf.LANDING)
    last = fly(flight, world)
    assert world.stepped_s is not None and last.status == rf.SUCCESS and all(command.frame is None for command in world.held)


def test_a_set_down_felt_for_a_moment_before_a_hold_is_not_felt_without_a_break_after_it():
    """The release needs the set-down felt for 0.3 s without a break. Two tenths before a hold and a tick after it are not that."""
    from drone_mission_core.set_down import MAX_TICK_GAP_S

    assert rf.HOLD_GAP_S > MAX_TICK_GAP_S and rr.SET_DOWN_HOLD_S > 0.2
    flight, world = stepped(None)
    low_since = held_until = opened = None
    for _ in range(20 * 900):
        if low_since is None and flight.state == rf.SET_DOWN and flight._set_down.phase == rr.SET_DOWN:
            low_since, world.throttle_override = world.t, flight_tests.EMPTY  # the throttle reads the empty hover's from here on
        if low_since is not None and world.entered_s is None and world.t - low_since >= 0.2 - 1.0e-6:
            world.delay_s = 0.0
            world.step_now()  # ...and after 0.2 s of that, the frame steps
        command = flight.update(world.readings())
        if world.stepped_s is not None and held_until is None and not world.state.hold:
            held_until = world.t
        if command.gripper == rf.OPEN and opened is None:
            opened = world.t
        world.apply(command)
        if command.status != rf.RUNNING or opened is not None:
            break
    assert world.stepped_s is not None and held_until - world.stepped_s >= 1.9 and opened is not None
    assert opened - held_until >= rr.SET_DOWN_HOLD_S - 0.06  # felt afresh, for the whole 0.3 s, after the hold
    assert not any(command.gripper for command in world.held)


def test_the_second_centred_over_the_handle_begins_again_after_a_hold():
    flight, world = stepped(None)
    held_until = descent_at = None
    for _ in range(20 * 200):
        if world.entered_s is None and flight.state == rf.CENTRE and flight._centred_since_s is not None and world.t - flight._centred_since_s >= 0.6:
            world.delay_s = 0.0
            world.step_now()  # centred for 0.6 s of the second the cone asks for, and the frame steps
        command = flight.update(world.readings())
        if world.stepped_s is not None and held_until is None and not world.state.hold:
            held_until = world.t
        world.apply(command)
        if flight.state == rf.CONE_DESCENT:
            descent_at = world.t
            break
    assert world.stepped_s is not None and held_until is not None and descent_at is not None
    assert descent_at - held_until >= rf.CENTRED_S - 0.06  # a whole second centred, watched, after the hold


def test_a_track_that_went_while_held_is_as_old_as_the_hold_and_is_not_flown_on_after_it():
    flight, world = stepped(rf.CENTRE)
    lost_at = held_until = None
    for _ in range(20 * 120):
        if world.stepped_s is not None:
            world.see_above_agl = 99.0  # nothing is seen from the moment of the step
        command = flight.update(world.readings())
        if world.stepped_s is not None and held_until is None and not world.state.hold:
            held_until = world.t
        world.apply(command)
        if flight.state == rf.LOST_TARGET:
            lost_at = world.t
            break
    assert held_until - world.stepped_s >= 1.9 and lost_at is not None
    assert lost_at - held_until <= 0.11  # at once: the track is two seconds old, over the 1.5 s it may be flown on


def test_a_step_before_the_gripper_ever_closed_makes_the_abort_a_landing_for_good():
    flight, world = stepped(rf.TRANSIT, shape=lambda since: (0.0, 10.0) if 0.0 <= since < 8.0 else (0.0, 0.0))  # back after 8 s
    assert flight.abort_mode() == rr.ABORT_RTL
    seen = {}
    for _ in range(20 * 60):
        command = flight.update(world.readings())
        seen.setdefault(world.stepped_s is not None, set()).add(flight.abort_mode())
        world.apply(command)
        if flight.state == rf.CONE_DESCENT:
            break
    assert seen[False] == {rr.ABORT_RTL} and seen[True] == {rr.ABORT_LAND}
    assert world.t - world.stepped_s > 12.0 and world.state.steps == 2 and world.state.shift == pytest.approx((0.0, 0.0), abs=0.01)  # the frame is back, and the abort is still a landing
    assert not flight.gripper_has_closed


def test_a_published_return_point_is_placed_through_the_takeoff_pair_as_it_stood_before_the_step():
    target = rr.ReturnTarget(rr.LATLON, *flight_tests.World().anchor.to_global(-6.0, 4.0))  # a published point 7 m from the takeoff
    flight, world = stepped(rf.CLIMB, plan=dict(return_target=target))
    last = fly(flight, world)
    assert last.status == rf.SUCCESS and math.hypot(world.bucket[0] + 6.0, world.bucket[1] - 4.0) < 0.4  # over the ground, where it was published
    # A mission that begins after a step takes no pair at all (the flight controller's latitude and longitude have moved): it returns to the takeoff.
    world = SteppedWorld()
    for tick in range(60):  # three seconds before the mission begins (the takeoff's), and the step in them
        if tick == 10:
            world.step_now()
        world.readings()
        world.apply(rf.Command())
    assert world.state.steps == 1 and not world.state.hold
    flight = world.flight = rf.RecoveryFlight(flight_tests.plan(position_step_guard=True, return_target=target))
    last = fly(flight, world)
    assert last.status == rf.SUCCESS and math.hypot(*world.bucket) < 0.4 and "cannot be placed" in " ".join(command.reason for command in world.commands) + flight.reason


def test_a_step_while_retreating_from_over_the_bucket_still_ends_two_metres_to_the_side_of_it():
    """RETREAT: three descents that took nothing, and the mission fails clear of the bucket. Its goal to the side is held in the local frame."""
    for shape in (stays, slides):
        flight, world = stepped(rf.RETREAT, shape=shape, grab_misses=3)
        last = fly(flight, world)
        assert world.stepped_s is not None and last.status == rf.FAILURE and "descents onto the handle" in last.reason
        assert math.hypot(world.pos[0] - (world.bucket[0] + 2.0), world.pos[1] - world.bucket[1]) < 0.4 and world.pos[2] > 2.0  # over the ground
        assert {point[4] for point in world.path if point[5]} == {rf.RETREAT} and world.moved_after_the_step(1.5) <= 0.3
        assert flight.abort_mode() == rr.ABORT_LAND


def test_a_place_taken_by_homing_and_one_fixes_are_still_agreeing_on_move_with_the_frame():
    marker = (1.5, -1.0)  # where the return point really is, as a home marker shows it: 1.8 m from the takeoff's coordinates

    def flown(step_when):
        flight = rf.RecoveryFlight(flight_tests.plan(position_step_guard=True, homing=True))
        world = SteppedWorld(home_fix=flight_tests.seen_within(marker))
        world.flight = flight
        noted, command = None, None
        for _ in range(20 * 900):
            if world.entered_s is None and step_when(flight):
                world.step_now()
                world.delay_s = 0.0
                noted = (flight.homed, flight._homing_candidate, flight.homing_takes)
            command = flight.update(world.readings())
            if noted is not None and len(noted) == 3:
                noted += ((flight.homed, flight._homing_candidate),)  # on the tick of the step: moved before anything else is done
            world.apply(command)
            if command.status != rf.RUNNING:
                break
        return flight, world, command, noted

    # The step comes with a place taken: it is the same place after, 10 m north in the frame, and it is not taken a second time.
    flight, world, last, (homed, _candidate, takes, (homed_after, _)) = flown(lambda f: f.homed is not None)
    assert takes == 1 and homed_after == pytest.approx((homed[0], homed[1] + 10.0), abs=1.0e-6)
    assert last.status == rf.SUCCESS and flight.homing_takes == 1 and math.hypot(world.bucket[0] - marker[0], world.bucket[1] - marker[1]) < 0.4
    # The step comes while fixes are agreeing on a place not yet taken: the agreement goes on from where it was.
    flight, world, last, (homed, candidate, takes, (_, candidate_after)) = flown(lambda f: f.homed is None and f._homing_candidate is not None)
    assert homed is None and takes == 0
    assert candidate_after[:2] == pytest.approx((candidate[0], candidate[1] + 10.0), abs=1.0e-6) and candidate_after[2] == candidate[2]  # the same place, agreeing since the same moment
    assert last.status == rf.SUCCESS and flight.homing_takes == 1 and math.hypot(world.bucket[0] - marker[0], world.bucket[1] - marker[1]) < 0.4


def test_the_boundary_and_the_search_move_with_the_frame():
    square = ((-20.0, -20.0), (70.0, -20.0), (70.0, 70.0), (-20.0, 70.0))
    flight, world = stepped(rf.SEARCH, pickup=(52.0, 30.0), boundary=square)
    last = fly(flight, world)
    assert last.status == rf.SUCCESS and math.hypot(*world.bucket) < 0.4
    searched = [point for point in world.path if point[4] == rf.SEARCH]
    assert all(-20.0 <= point[1] <= 70.0 and -20.0 <= point[2] <= 70.0 for point in searched)  # over the ground, inside the boundary throughout
