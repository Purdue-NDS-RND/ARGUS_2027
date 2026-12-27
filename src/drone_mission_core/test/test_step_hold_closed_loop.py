"""The hold through a step of the local frame, in a closed loop with a model of ArduCopter's Guided mode.

The model is built from Copter-4.6.3's source (read in the sim image), as far as the horizontal hold goes:

  AC_PosControl::update_xy_controller   position error -> velocity target (P, PSC_POSXY_P, through the square-root
                                        controller) -> acceleration target (PID on the velocity error, PSC_VELXY_P and
                                        _I), limited to the lean of ANGLE_MAX
  AC_PosControl::init_xy_controller     the target position is the present one, the desired velocity the present one,
                                        and the velocity PID's integrator is loaded with the acceleration target: read
                                        from the lean angles only when the controller is NOT active (is_active_xy),
                                        and otherwise left as it stands
  AC_PosControl::handle_ekf_xy_reset    on a reset the estimator reports, the target moves with the position
  ModeGuided::pva_control_start         runs init_xy_controller whenever the kind of setpoint changes (position,
                                        velocity)
  ModeGuided::angle_control_run         an attitude target: no horizontal position control at all; level after
                                        GUID_TIMEOUT without one
  ModeGuided::pos_control_run           input_pos_xyz: the target is shaped toward the destination within WPNAV_ACCEL
                                        and PSC_JERK_XY

with the sim recovery vehicle's own numbers (dataflash log 109: PSC_POSXY_P 1, PSC_VELXY_P 2, PSC_VELXY_I 1, ANGLE_MAX
30 degrees, WPNAV_ACCEL 2.5 m/s/s, PSC_JERK_XY 5 m/s/s/s, ATC_INPUT_TC 0.15 s, GUID_TIMEOUT 3 s). The vehicle is a
point with drag, a lean that follows its target in ATC_INPUT_TC, and the bucket as a pendulum under it.

The mission's side is the real one: position_step.StepFollower on 30 Hz poses and recovery_flight.RecoveryFlight's
hold at 20 Hz, each command reaching the flight controller a tick and a link's delay after it was decided.

On 27 December 2026 the hold then flown (the point and a zero velocity by turns while the frame moved) crashed the
sim vehicle in a slide (log 109): 3.6 m/s and 60 degrees of pitch from a standstill. `FlippingHold` is that hold; the
model has to reproduce the runaway with it, and stand still with the hold as it now is.
"""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import test_recovery_flight as flight_tests  # noqa: E402
from drone_mission_core import position_step as ps  # noqa: E402
from drone_mission_core import recovery_flight as rf  # noqa: E402
from test_position_step import shape_a, shape_b, shape_c  # noqa: E402  (each steps at 2 s)

G = 9.80665
STEP_S = 2.0
POS, VEL, ANGLE = "position", "velocity", "angle"
PSC_POSXY_P, PSC_VELXY_P, PSC_VELXY_I = 1.0, 2.0, 1.0
ACCEL_MAX = G * math.tan(math.radians(30.0))  # ANGLE_MAX
WPNAV_ACCEL, PSC_JERK_XY, WPNAV_SPEED = 2.5, 5.0, 10.0
ATC_INPUT_TC, GUID_TIMEOUT_S = 0.15, 3.0
DRAG_PER_S = 0.35  # the vehicle's drag: a 6 m/s wind is held against with 12 degrees of lean
LOAD_SHARE, PENDULUM_M = 1.0 / 1.755, 0.72  # the bucket's mass over the vehicle's, and what it hangs on
DT = 1.0 / 400.0
LINK_DELAY_S = 0.02


def _limited(vector, most):
    size = math.hypot(*vector)
    return vector if size <= most or size == 0.0 else (vector[0] * most / size, vector[1] * most / size)


def _sqrt_controller(error, p, second_limit):
    """AP_Math's sqrt_controller, for one axis of a vector handled by its length."""
    size = math.hypot(*error)
    if size == 0.0:
        return (0.0, 0.0)
    linear = second_limit / (p * p)
    speed = p * size if size <= linear else math.sqrt(2.0 * second_limit * (size - 0.5 * linear))
    return (error[0] * speed / size, error[1] * speed / size)


class Guided:
    """The vehicle and its flight controller. Everything the controller sees of position is in the frame: true + offset."""

    def __init__(self, offset, resets, wind=(0.0, 0.0), bucket=True):
        self.offset, self.resets, self.wind, self.bucket = offset, sorted(resets), wind, bucket
        self.t = 0.0
        self.p, self.v = [0.0, 0.0], [0.0, 0.0]
        self.carried = 1.0 + (LOAD_SHARE if bucket else 0.0)  # the lean's acceleration is the whole weight's: on the vehicle alone it is this much more, and the bucket pulls back
        trim = (-DRAG_PER_S * wind[0] / self.carried, -DRAG_PER_S * wind[1] / self.carried)  # the lean that holds the vehicle still in this wind
        self.lean = list(trim)  # the horizontal acceleration the vehicle's attitude gives, now
        self.theta, self.theta_rate = [0.0, 0.0], [0.0, 0.0]  # the bucket's swing
        self.submode, self.active = POS, True
        self.destination = (0.0, 0.0)
        self.pos_desired, self.vel_desired, self.accel_desired = [0.0, 0.0], [0.0, 0.0], [0.0, 0.0]
        self.accel_target, self.integrator = trim, list(trim)
        self.lean_asked, self.lean_asked_s = (0.0, 0.0), 0.0
        self.inbox = []  # (arrives at, kind, payload)
        self.inits = 0
        self._offset_before = offset(0.0)

    def reported(self):
        shift = self.offset(self.t)
        return (self.p[0] + shift[0], self.p[1] + shift[1])

    def send(self, kind, payload):
        self.inbox.append((self.t + LINK_DELAY_S, kind, payload))

    def _init_xy_controller(self):
        self.inits += 1
        self.pos_desired, self.vel_desired, self.accel_desired = list(self.reported()), list(self.v), [0.0, 0.0]
        if not self.active:
            self.accel_target = tuple(self.lean)  # lean_angles_to_accel_xy
        self.integrator = list(_limited(self.accel_target, ACCEL_MAX))
        self.active = True

    def _take(self, kind, payload):
        if kind == ANGLE:
            self.submode, self.active = ANGLE, False  # (the horizontal controller is no longer run: inactive within a tick)
            self.lean_asked, self.lean_asked_s = payload, self.t
            return
        if kind != self.submode:
            self._init_xy_controller()  # pva_control_start
            self.submode = kind
        if kind == POS:
            self.destination = payload

    def step(self):
        for message in [message for message in self.inbox if message[0] <= self.t]:
            self.inbox.remove(message)
            self._take(message[1], message[2])
        shift = self.offset(self.t)
        if self.resets and self.t >= self.resets[0] - 0.01 and math.hypot(shift[0] - self._offset_before[0], shift[1] - self._offset_before[1]) > 0.4:
            self.resets.pop(0)  # handle_ekf_xy_reset, on the controller's tick the position stepped: the target keeps its distance from the position
            self.pos_desired = [self.pos_desired[0] + shift[0] - self._offset_before[0], self.pos_desired[1] + shift[1] - self._offset_before[1]]
        self._offset_before = shift
        here = self.reported()
        if self.submode == ANGLE:
            asked = self.lean_asked if self.t - self.lean_asked_s <= GUID_TIMEOUT_S else (0.0, 0.0)
        else:
            # The shaped target: toward the destination (position) or to a stop (velocity), within the acceleration and the jerk.
            if self.submode == POS:
                to_go = (self.destination[0] - self.pos_desired[0], self.destination[1] - self.pos_desired[1])
                wanted = _limited(_sqrt_controller(to_go, PSC_JERK_XY / WPNAV_ACCEL, WPNAV_ACCEL), WPNAV_SPEED)
            else:
                wanted = (0.0, 0.0)
            accel = _limited(((wanted[0] - self.vel_desired[0]) * PSC_JERK_XY / WPNAV_ACCEL, (wanted[1] - self.vel_desired[1]) * PSC_JERK_XY / WPNAV_ACCEL), WPNAV_ACCEL)
            change = _limited((accel[0] - self.accel_desired[0], accel[1] - self.accel_desired[1]), PSC_JERK_XY * DT)
            for axis in (0, 1):
                self.accel_desired[axis] += change[axis]
                self.vel_desired[axis] += self.accel_desired[axis] * DT
                self.pos_desired[axis] += self.vel_desired[axis] * DT
            correction = _sqrt_controller((self.pos_desired[0] - here[0], self.pos_desired[1] - here[1]), PSC_POSXY_P, WPNAV_ACCEL)
            error = (correction[0] + self.vel_desired[0] - self.v[0], correction[1] + self.vel_desired[1] - self.v[1])
            for axis in (0, 1):
                self.integrator[axis] += PSC_VELXY_I * error[axis] * DT
            self.integrator = list(_limited(self.integrator, ACCEL_MAX))
            self.accel_target = _limited(tuple(PSC_VELXY_P * error[axis] + self.integrator[axis] + self.accel_desired[axis] for axis in (0, 1)), ACCEL_MAX)
            asked = self.accel_target
        for axis in (0, 1):
            self.lean[axis] += (asked[axis] - self.lean[axis]) * DT / ATC_INPUT_TC
            pull = LOAD_SHARE * G * self.theta[axis] if self.bucket else 0.0
            accel = self.lean[axis] * self.carried + DRAG_PER_S * (self.wind[axis] - self.v[axis]) + pull
            self.theta_rate[axis] += ((-G * self.theta[axis] - accel) / PENDULUM_M - 0.2 * self.theta_rate[axis]) * DT
            self.theta[axis] += self.theta_rate[axis] * DT
            self.v[axis] += accel * DT
            self.p[axis] += self.v[axis] * DT
        self.t += DT

    def lean_deg(self):
        return math.degrees(math.atan(math.hypot(*self.lean) / G))


class GuardedHold:
    """The mission's side as it is: the flight held in CHECKS (a hover on its commanded point) with the guard on."""

    def __init__(self, goal=None, goal_from_s=0.0):
        self.flight = rf.RecoveryFlight(flight_tests.plan(position_step_guard=True))
        self.goal, self.goal_from_s, self.stepped = goal, goal_from_s, False  # with a goal the vehicle hovers, then sets off for it as in TRANSIT, until the first step

    def command(self, t, reported, velocity, lean, state):
        self.stepped = self.stepped or state.hold or bool(state.steps)
        if self.goal is not None and not self.stepped:
            self.flight.update(rf.Readings(now_s=t, e=reported[0], n=reported[1], up=5.0, yaw_rad=math.pi / 2.0, agl_m=5.0, agl_from_rangefinder=True, range_age_s=0.05, mode="GUIDED", step=rf.FrameStep(state.shift, False, state.steps), lean_en=lean, velocity_en=velocity))  # fmt: skip
            return (POS, self.goal if t >= self.goal_from_s else (0.0, 0.0))
        if reported is None:  # (the mission's thin side: no position)
            reading = rf.Readings(now_s=t, agl_m=5.0, mode="GUIDED", step=rf.FrameStep(state.shift, False, state.steps))
            command = self.flight.update(reading)
            return (VEL, None) if command.stand else None
        reading = rf.Readings(
            now_s=t, e=reported[0], n=reported[1], up=5.0, yaw_rad=math.pi / 2.0, agl_m=5.0, agl_from_rangefinder=True, range_age_s=0.05, mode="GUIDED",
            step=rf.FrameStep(state.shift, state.hold and not state.lost, state.steps), lean_en=lean, velocity_en=velocity,
        )  # fmt: skip
        command = self.flight.update(reading)
        assert command.status == rf.RUNNING and command.frame == rf.LOCAL and command.gripper is None and command.mode is None
        return (ANGLE, command.lean) if command.lean is not None else (POS, (command.e, command.n))


class FlippingHold:
    """The hold as flown on 27 December 2026 (commit 2a7339c): where the vehicle was when the step came, moved with the
    frame, and on each tick the frame had moved more than 0.05 m the other kind of setpoint from the tick before."""

    def __init__(self):
        self.point = self.shift = None
        self.zero_velocity = False

    def command(self, t, reported, velocity, lean, state):
        if self.shift is None:
            self.shift = state.shift
        moved = (state.shift[0] - self.shift[0], state.shift[1] - self.shift[1])
        self.shift = state.shift
        if not state.hold:
            self.point, self.zero_velocity = None, False
            return (POS, (0.0 + state.shift[0], 0.0 + state.shift[1]))  # the mission's own point, moved with the frame
        if self.point is None:
            self.point = reported
        else:
            self.point = (self.point[0] + moved[0], self.point[1] + moved[1])
        self.zero_velocity = not self.zero_velocity if math.hypot(*moved) > 0.05 else False
        return (VEL, None) if self.zero_velocity else (POS, self.point)


def resets_of(shape):
    """When the estimator reports a reset: each one-sample step. A slide has none after its first sample."""
    return {shape_a: [STEP_S, STEP_S + 60.0], shape_b: [STEP_S, STEP_S + 0.2], shape_c: [STEP_S]}.get(shape, [])


def fly(hold, shape, wind=(0.0, 0.0), seconds=9.0, bucket=True, may_be_lost=False):
    """The closed loop. Returns how far the vehicle went over the ground in the 3 s after the step, its top speed and
    largest lean in them, where it was at the end, and the model."""
    model = Guided(shape, resets_of(shape), wind, bucket)
    follower = ps.StepFollower()
    before = None  # the velocity at the pose before, for the pair's mean
    pending = None  # the command decided on the last tick: published on this one
    seen = None  # the newest pose: (reported position, velocity, lean)
    at_step = None
    moved = top_speed = top_lean = 0.0
    for index in range(int(seconds / DT)):
        t = index * DT
        if index % 400 % 13 == 0 and (index % 400) // 13 < 30:  # 30 poses a second
            reported, velocity = model.reported(), tuple(model.v)
            follower.add(int(round(t * 1.0e9)), reported, velocity if before is None else (0.5 * (velocity[0] + before[0]), 0.5 * (velocity[1] + before[1])))
            before, seen = velocity, (reported, velocity, tuple(model.lean))
        if index % 20 == 0 and seen is not None:  # the mission's tick, 20 a second
            if pending is not None:
                model.send(*pending)  # (None: no setpoint of its own this tick; the executor publishes the last one again)
            pending = hold.command(t, seen[0], seen[1], seen[2], follower.state(int(round(t * 1.0e9))))
        model.step()
        if at_step is None and t >= STEP_S:
            at_step = tuple(model.p)
        if at_step is not None and t <= STEP_S + 3.0:
            moved = max(moved, math.hypot(model.p[0] - at_step[0], model.p[1] - at_step[1]))
            top_speed, top_lean = max(top_speed, math.hypot(*model.v)), max(top_lean, model.lean_deg())
    assert may_be_lost or not follower.state(0).lost
    return moved, top_speed, top_lean, tuple(model.p), model


WIND = (4.0, -4.5)  # 6 m/s from the south-west: held against with 12 degrees of lean


def test_the_model_holds_a_point_and_comes_back_to_it_as_the_flight_controller_does():
    """Before anything is asked of it: the model hovers on its point in calm and in wind, and a step that stays, which
    the estimator reports, moves nothing when the mission's point moves with it (the flight of 27 December, log 103)."""
    for wind in ((0.0, 0.0), WIND):
        moved, top_speed, _lean, end, model = fly(GuardedHold(), lambda t: (0.0, 0.0), wind)
        assert moved < 0.02 and top_speed < 0.02 and model.inits == 0
    # And a point 3 m away is flown to within the shaped acceleration, and held.
    model = Guided(lambda t: (0.0, 0.0), [])
    model.send(POS, (3.0, 0.0))
    top = 0.0
    for _ in range(int(12.0 / DT)):
        model.step()
        top = max(top, math.hypot(*model.v))
    assert math.hypot(model.p[0] - 3.0, model.p[1]) < 0.1 and 0.8 < top < 3.0


@pytest.mark.parametrize("wind", [(0.0, 0.0), WIND])
def test_the_hold_flown_on_27_december_runs_away_in_a_slide_as_it_did_in_the_flight(wind):
    """Log 109: still, then 3.6 m/s within 1.2 s of the step and 60 degrees of pitch. Each change of setpoint kind zeroes
    the velocity error and keeps the acceleration target, ten times a second, so nothing ever brakes."""
    moved, top_speed, top_lean, _end, model = fly(FlippingHold(), shape_c, wind)
    assert top_speed > 2.0 and moved > 2.0 and top_lean > 20.0 and model.inits >= 8  # (the flight: 3.6 m/s, and past 30 degrees)
    # The same hold through a step in one sample changed kind once and held: why the first flights did not show it.
    moved, top_speed, _lean, _end, _model = fly(FlippingHold(), shape_a, wind)
    assert moved < 0.3 and top_speed < 0.5


@pytest.mark.parametrize("bucket", [True, False])
@pytest.mark.parametrize("wind", [(0.0, 0.0), WIND])
@pytest.mark.parametrize("shape", [shape_a, shape_b, shape_c])
def test_the_hold_stands_still_through_every_shape_of_step_in_calm_and_in_wind_with_the_bucket_on(shape, wind, bucket):
    moved, top_speed, top_lean, end, model = fly(GuardedHold(), shape, wind, bucket=bucket)
    assert moved <= 0.3, (moved, top_speed, top_lean)
    assert top_speed <= 0.5 and top_lean <= rf.STEP_LEAN_MAX_DEG + 0.5
    assert math.hypot(*end) <= 0.45  # and 7 s after the step it is still there: the position controller was given back, and holds
    assert model.submode == POS and model.inits <= 2  # given back once (twice for a step and a step back): no train of restarts


@pytest.mark.parametrize("shape", [shape_a, shape_c])
def test_a_step_met_while_speeding_up_is_braked_and_the_lean_of_speeding_up_is_not_kept(shape):
    """The flight of 27 December with the step in TRANSIT (log 126): 4.4 m/s and still speeding up when the frame
    stepped, having set off 3 s before and slowly at first. The hold kept the lean of the second before, which was the lean of speeding up, and the damping met it at
    2.2 m/s: the vehicle flew on at that for the 2.5 s of the hold, level, 8.4 m in 3 s. A lean is kept only if the
    vehicle was slow and steady on every tick of that second. It is braked, as hard as the lean's bound lets."""
    def setting_off():  # hovering, and off for a point 60 m north one second before the step
        return GuardedHold(goal=(0.0, 60.0), goal_from_s=STEP_S - 1.0)

    speed_at_step = math.hypot(*fly(setting_off(), shape, seconds=STEP_S)[4].v)
    assert speed_at_step >= 1.5  # (it is under way, and speeding up: the second before the step has ticks of standing and ticks of leaning into it)
    moved, _, top_lean, _, model = fly(setting_off(), shape, seconds=STEP_S + 2.5)
    assert math.hypot(*model.v) <= 0.5  # (2.2 m/s in the flight)
    most = 9.80665 * math.tan(math.radians(rf.STEP_LEAN_MAX_DEG))
    assert moved <= speed_at_step**2 / (2.0 * most) + speed_at_step / rf.STEP_DAMPING_PER_S + 1.0  # the way a stop takes, and no coasting
    assert top_lean <= rf.STEP_LEAN_MAX_DEG + 6.0  # (the lean it had when the step came is the model's own)


def test_the_position_controller_is_given_back_once_with_the_vehicle_near_still_and_the_lean_is_bounded_in_size_and_time():
    hold = GuardedHold()
    kinds = []
    original = hold.command
    hold.command = lambda *args: kinds.append((args[0], original(*args))) or kinds[-1][1]
    moved, _speed, _lean, _end, model = fly(hold, shape_c, WIND)
    leaning = [t for t, (kind, _payload) in kinds if kind == ANGLE]
    assert leaning and STEP_S <= leaning[0] <= STEP_S + 0.06  # from the tick the step came
    assert 1.0 <= leaning[-1] - leaning[0] <= rf.STEP_LEAN_LIMIT_S  # through the slide, and no longer than the bound
    after = [kind for t, (kind, _payload) in kinds if t > leaning[-1]]
    assert after and set(after) == {POS}  # then the point, and never the lean again in this hold
    assert all(math.hypot(*payload) <= G * math.tan(math.radians(rf.STEP_LEAN_MAX_DEG)) + 1.0e-9 for _t, (kind, payload) in kinds if kind == ANGLE)
    # A frame that never stops moving fast: the lean is used for its bound and no more, and the point is what is left.
    hold, kinds = GuardedHold(), []
    original = hold.command
    hold.command = lambda *args: kinds.append((args[0], original(*args))) or kinds[-1][1]
    fly(hold, lambda t: (0.0, 0.0) if t < STEP_S else (0.0, 5.0 + 0.6 * math.sin(3.0 * (t - STEP_S))), seconds=8.5, may_be_lost=True)
    leaning = [t for t, (kind, _payload) in kinds if kind == ANGLE]
    assert 3.0 <= 0.05 * len(leaning) <= rf.STEP_LEAN_LIMIT_S + 0.06  # (in stretches: such a frame is still for a moment each time it turns)
    assert all(kind == POS for t, (kind, _payload) in kinds if t > leaning[-1])


def test_a_position_that_goes_in_the_middle_of_a_lean_leaves_the_flight_controller_holding_and_not_an_attitude_standing():
    class PositionGoes(GuardedHold):
        def command(self, t, reported, velocity, lean, state):
            return super().command(t, reported if t < STEP_S + 0.4 else None, velocity, lean, state)

    for wind in ((0.0, 0.0), WIND):
        moved, top_speed, top_lean, end, model = fly(PositionGoes(), shape_c, wind, seconds=12.0)
        assert model.submode == VEL and model.inits == 1  # one zero velocity took the attitude's place: the controller holds by its own estimate
        assert top_speed < 2.5 and math.hypot(*end) < 2.5 and math.hypot(*model.v) < 0.1  # it goes with what is left of the slide, as without the guard, and stops


def test_with_no_lean_or_no_velocity_to_go_by_the_hold_is_level_and_undamped_and_still_no_position_is_chased():
    """Any position setpoint while the frame slides is chased: `PointOnly` is the hold's point moved with the frame at
    every tick and nothing else, and the vehicle goes 1.6 m with it. So without the vehicle's own lean the attitude is
    level, and without its velocity it is not damped: in calm air that stands still too."""

    class Blind(GuardedHold):
        def command(self, t, reported, velocity, lean, state):
            return super().command(t, reported, None, None, state)

    class PointOnly(FlippingHold):
        def command(self, t, reported, velocity, lean, state):
            kind, payload = super().command(t, reported, velocity, lean, state)
            return (POS, self.point if self.point is not None else payload)

    moved, top_speed, _lean, _end, model = fly(PointOnly(), shape_c)
    assert model.inits == 0 and moved > 1.0 and top_speed > 1.0
    moved, top_speed, top_lean, _end, model = fly(Blind(), shape_c)
    assert moved <= 0.3 and top_speed <= 0.5 and model.submode == POS and model.inits == 1
