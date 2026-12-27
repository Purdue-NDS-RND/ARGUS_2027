"""The recovery flight (REC-2): the states of the `package_recovery` mission. No ROS.

`RecoveryFlight(plan).update(readings)` is one tick: what the vehicle knows
goes in (`Readings`), what it should do comes out (`Command`: a setpoint in
the local or the global frame, a gripper command, a mode, and whether the
mission goes on). The mission (drone_mission_demo/missions/
package_recovery_mission.py) is the thin side: it fills the readings from
the mission context and hands the command to it.

The states, in order:

  CHECKS         a position, a height above the ground and the pickup's place
                 in the local frame; the takeoff's place in both frames is
                 taken here, for the way back.
  TRANSIT        to the pickup's coordinates at `transit_height_m` (15 m).
  ACQUIRE        hold there for a confirmed track of the bucket or the X.
  SEARCH         none: an expanding square at `search_height_m` (20 m) and
                 `search_speed_mps` (4 m/s) about the pickup's coordinates.
  APPROACH       over the track at `approach_height_m` (6 m).
  CENTRE         the hook over the handle, `centre_above_handle_m` (3 m)
                 above it; the empty hover's throttle is taken here.
  CONE_DESCENT   down the cone (cone_descent.py): descend, hold, climb, lost
                 or abort, on the hook's own error and height.
  ENGAGE         recovery_grip.Engage: past the handle, the gripper closed,
                 its acknowledgement.
  LIFT           up by the suspension's length and half a metre.
  VERIFY_ATTACH  recovery_grip.AttachCheck on the hold's throttle. Not
                 attached: back to CENTRE.
  CLIMB          to `carry_height_m`.
  RETURN         recovery_return.return_goal: a global setpoint with GPS
                 trusted, a local one otherwise, walked along the leg (over
                 whole pendulum periods with swing shaping on).
  SET_DOWN       recovery_return.SetDown: lower, set down, release through
                 the guard, confirm.
  CLEAR          up and `clear_aside_m` (2 m) to the side.
  LANDING        the flight controller's own landing there, beside the bucket
                 (`land_after`, on unless the sequence says otherwise); then
                 COMPLETE.

and to the side:

  ABORT_CLIMB    the cone gave the attempt up, or the engage was refused:
                 back up to CENTRE's height and try again.
  LOST_TARGET    the track is gone (the cone's own 1.5 s hold is served
                 first): climb until the picture's footprint covers three
                 standard deviations of where it was, 10 m at most; a track
                 again is CENTRE again, none is a SEARCH.
  CARRYING_FAULT with the bucket on the hook and no way on: nothing is let
                 go, the vehicle lands with it, and the mission fails once it
                 is down.

  RETREAT        the mission is failing with the vehicle over the bucket and
                 nothing on the hook: up to CENTRE's height and `clear_aside_m`
                 to the side first, so that whatever follows the failure (an
                 RTL's climb, or a landing) does not begin over the bucket.
                 After the release every failure goes this way: the bucket
                 just set down is under the vehicle. With no height above
                 the ground, or no position, it holds there, for as long as
                 RETREAT may last, and only then fails where it is.

What follows a failure is the executor's abort, and `abort_mode()` says which
mode it asks for: RTL while the gripper has never closed and there is a
position to fly home on, LAND otherwise (recovery_return.py, "Abort").

Three attempts at the handle in all (`max_attempts`); then the mission
fails. Before the gripper has been told to close the mission also fails when
its time budget runs out or a state outstays its limit; once it has, until
the attach check has said the hook is empty, and with the bucket on, either
is a CARRYING_FAULT (the budget alone does not stop the way back: it counts
again once the bucket is let go). The bucket lost on the way (recovery_grip.LoadWatch)
fails the mission where it is.

Below CENTRE the height is the rangefinder's or there is none: the cone, the
engage and the lift do not go by a height above home. Above it, a descent
(APPROACH, CENTRE) needs a confirmed track under 0.5 s old; without one the
height is held. The cone and the engage go by the bucket's own track, never
by the X's. A landing the flight asks for is asked again every LAND_RETRY_S
until the flight controller says landed. The engage flown is the plunge; a
sweep is refused when the plan is made.

GPS is taken as trusted while there is a fix, unless the plan says
`gps_untrusted` (then no global setpoint is ever commanded) or the GPS health
monitor says UNTRUSTED (REC-6: `Readings.gps_trusted` False; then none is
commanded while it says so, the abort is a landing, and the way back is flown
in the local frame as far as it may be).

With the flag `position_step_guard` on, the mission gives the flight what the position step guard says of the
local frame each tick (`Readings.step`, position_step.py): when the frame itself steps (the flight controller's
estimator takes a position it had been rejecting), everything the flight holds in that frame is moved by the
step, the flight holds where it is while the step is followed and for a second after, and from the first step
on the way back is flown in the local frame only and a failure's abort is a landing ("The local frame steps",
below). With the flag off none of it is looked at.

Every height in the plan is above the ground. The commanded height is walked
in the local frame from where the vehicle is, by the difference between the
height above the ground it has and the one it should have, so nothing here
needs to know where the ground is in the local frame.

The standard library and this package's rules.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import Any, List, Optional, Sequence, Tuple

from . import cone_descent as cone_rule
from . import recovery_grip as grip
from . import recovery_return as back
from .safety_limits import capped_speed

FLAG = "package_recovery"
UNTRUSTED_FLAG = "recovery_gps_untrusted"
SWING_FLAG = grip.SWING_FLAG
STEP_FLAG = "position_step_guard"  # position_step.FLAG (a test holds the two together)
HOMING_FLAGS = ("marker_homing", "keyframe_homing")  # REC-7b: either makes the mission take the estimator's track of the home marker or of the takeoff point for the last metres home
# Flags the spec names whose behaviour is another feature's and not built yet: a sequence that turns one on is
# refused on the ground, not flown as if it were there.
UNBUILT_FLAGS = {
    "recovery_telemetry": "the recovery telemetry is not built",
    "visual_attach_check": "nothing tracks the bucket in the hook camera yet (REC-1)",
}

(CHECKS, TRANSIT, ACQUIRE, SEARCH, APPROACH, CENTRE, CONE_DESCENT, ENGAGE, LIFT, VERIFY_ATTACH, CLIMB, RETURN, SET_DOWN, CLEAR, COMPLETE) = (
    "CHECKS", "TRANSIT", "ACQUIRE", "SEARCH", "APPROACH", "CENTRE", "CONE_DESCENT", "ENGAGE", "LIFT", "VERIFY_ATTACH", "CLIMB", "RETURN", "SET_DOWN", "CLEAR", "COMPLETE",
)  # fmt: skip
ABORT_CLIMB, LOST_TARGET, CARRYING_FAULT, FAILED, LANDING, RETREAT = "ABORT_CLIMB", "LOST_TARGET", "CARRYING_FAULT", "FAILED", "LANDING", "RETREAT"
OVER_BUCKET = (APPROACH, CENTRE, CONE_DESCENT, ENGAGE, LIFT, VERIFY_ATTACH, ABORT_CLIMB, LOST_TARGET)  # a failure here retreats first
CARRYING = (CLIMB, RETURN, SET_DOWN, CARRYING_FAULT)  # the bucket is on the hook

RUNNING, SUCCESS, FAILURE = "running", "success", "failure"
LOCAL, GLOBAL = back.LOCAL, back.GLOBAL
CLOSE, OPEN = "close", "open"
LAND = "LAND"

ARRIVE_M = 2.0  # at a transit or search waypoint
OVER_M = 1.0  # over the track, for the approach
CENTRED_M = 0.3  # the hook this close over the handle, and
CENTRED_S = 1.0  # for this long, before the cone is entered
HEIGHT_M = 0.3  # at a height
ACQUIRE_S = 5.0  # held over the pickup's coordinates for a track before searching
APPROACH_SPEED_MPS = 2.0
CLIMB_RATE_MPS = 0.5
LIFT_RATE_MPS = 0.3
ENGAGE_BELOW_M = 0.1  # the cone hands over to the engage with the hook this far above the handle
TRACK_GONE_S = 1.5  # with no track for this long outside the cone: LOST_TARGET (the cone has its own 1.5 s)
LOST_MAX_HEIGHT_M = 10.0
LOST_WAIT_S = 5.0  # at the top of the lost climb, for a track, before searching
VERIFY_EXTRA_S = 5.0  # the attach check's hold may run this much over, waiting for fresh throttle
ARRIVED_BACK_M = 0.3
LOW_HEIGHT_MAX_AGE_S = 0.5  # below CENTRE the height is the rangefinder's, from a reading no older than this
NO_POSITION_S = 1.0  # without a position for this long: the mission fails (or lands with the bucket)
LAND_RETRY_S = 2.0  # a landing asked for and not yet seen is asked for again this often
RTL_AGAIN_AFTER_S = 2.0  # a pose and a fix for this long before a failure's abort is RTL again
CARRY_LAND_LIMIT_S = 120.0  # a carrying fault's landing not seen for this long: the mission fails, and the executor's abort takes over
HOMING_MAX_CORRECTION_M = 4.0  # a homing fix further than this (and the drift allowed for) from where the return point was thought to be is not believed
HOMING_RELATCH_M = 0.3  # fixes within this of one another are one place; one further than this from the place taken is another place
HOMING_AGREE_S = 1.0  # a place is taken only after fixes have agreed on it for this long: one sighting decides nothing
HOMING_KEEP_S = 8.0  # a place taken and not seen again for this long on the way back is given up: the way back is by the coordinates again
HOMING_MAX_TAKES = 3  # places taken in one way back, at most (each begins the way back anew)
HOMING_GAP_S = 0.6  # fixes agreeing on a place must keep coming: a gap longer than this and the agreement is counted from the start again
HOMING_WAIT_S = 3.0  # arrived at the coordinates with fixes still agreeing on a place: the set-down waits this long, at most, for the place to be taken
HOMING_MAX_LEG_CHANGES = 8  # changes of the way back to or from a place taken; past this, homing is off for this way back (not a fault)
MAX_RETURN_LEGS = 5  # the way back is begun again (the goal or its frame changed) at most this often
GEOFENCE_MARGIN_M = 5.0  # the pickup and the search stay this far inside the flight boundary, when one is given
MAX_TICK_S = 0.2  # a longer gap between ticks walks a setpoint no further than this much time
CHECKS_S = 10.0
MAX_PICKUP_DISTANCE_M = 1000.0  # a pickup further than this from the vehicle is a mistake in the coordinates
# How long a state may last before it is given up (seconds). RETURN's and SEARCH's are worked out from their legs.
STATE_LIMIT_S = {TRANSIT: 120.0, APPROACH: 60.0, CENTRE: 60.0, CONE_DESCENT: 90.0, ENGAGE: 30.0, LIFT: 30.0, VERIFY_ATTACH: 15.0, CLIMB: 30.0, SET_DOWN: 120.0, CLEAR: 30.0, ABORT_CLIMB: 30.0, LOST_TARGET: 60.0, LANDING: 90.0, RETREAT: 40.0}  # fmt: skip
LEG_SLACK_S = 30.0
# The position step guard (flag position_step_guard).
STEP_HOLD_LIMIT_S = 60.0  # held for steps of the local frame this long in all: a frame that keeps stepping is not one to fly in, and it is no position
STEP_MOVING_M = 0.05  # the frame moved more than this since the last tick: it is moving fast, and the hold leans instead of holding a point (see _hold_for_step)
STEP_TRIM_S = 1.0  # the lean the hold keeps is the vehicle's own over this long before the step,
STEP_TRIM_MAX_MPS = 1.5  # if it was no faster than this on every tick of it
STEP_TRIM_STEADY_MPS = 0.25  # and its velocity never further than this from its mean over them; otherwise the hold is level (see _standing_lean)
STEP_DAMPING_PER_S = 1.5  # m/s/s of lean against each m/s of reported velocity while leaning
STEP_LEAN_MAX_DEG = 20.0  # the most the hold leans, trim and damping together (the flight controller's own limit is 30)
STEP_LEAN_LIMIT_S = 4.0  # the most a hold leans in all; the slides in the logs move fast for 1.1 s
STEP_STILL_S = 0.3  # the frame not moving fast for this long, and
STEP_HANDBACK_MPS = 0.3  # the vehicle no faster than this: the position controller is given back
HOLD_GAP_S = 0.25  # the mission's clock moves on this much over each hold: more than the gap a rule takes for unbroken watching (set_down.MAX_TICK_GAP_S), so nothing that must be seen without a break is counted across a hold


@dataclass(frozen=True)
class Plan:
    """The mission's configuration, checked."""

    hook_below_m: float  # how far the hook's tip hangs under where the height above the ground reads the vehicle to be
    suspension_length_m: float  # from the hook to the bucket's bottom, hanging
    vehicle_kg: float
    load_kg: float
    capture_half_width_m: float = 0.1
    hook_forward_left_m: Tuple[float, float] = (0.0, 0.0)
    handle_up_m: float = 0.3  # the handle above the ground, the bucket standing
    transit_height_m: float = 15.0
    search_height_m: float = 20.0
    search_speed_mps: float = 4.0
    search_waypoints: Tuple[Tuple[float, float], ...] = ()  # east and north from the pickup's coordinates
    approach_height_m: float = 6.0
    centre_above_handle_m: float = 3.0
    carry_height_m: float = 5.0
    carry_speed_mps: float = 1.0
    swing_shaping: bool = False
    pendulum_m: float = 0.7  # the hinge to the middle of what hangs, for the shaping
    gps_untrusted: bool = False
    homing: bool = False  # REC-7b: take a homing fix for the last metres home
    return_target: back.ReturnTarget = back.ReturnTarget(back.TAKEOFF)
    engage: grip.EngagePlan = grip.EngagePlan()
    footprint_per_metre: float = 0.9  # the picture's shorter side on the ground, per metre of height
    clear_aside_m: float = 2.0
    time_budget_s: float = 600.0
    max_attempts: int = 3
    land_after: bool = True  # land beside the bucket once clear of it; false leaves the vehicle hovering there for the next mission
    position_step_guard: bool = False  # follow the local frame's own steps (Readings.step); off, nothing of the guard's is looked at

    def __post_init__(self) -> None:
        positive = ("suspension_length_m", "vehicle_kg", "load_kg", "capture_half_width_m", "transit_height_m", "search_height_m", "search_speed_mps", "approach_height_m", "centre_above_handle_m", "carry_height_m", "carry_speed_mps", "pendulum_m", "footprint_per_metre", "time_budget_s")  # fmt: skip
        for name in positive + ("hook_below_m", "handle_up_m", "clear_aside_m"):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0.0 or (name in positive and value <= 0.0):
                raise ValueError(f"{name} must be a number {'above 0' if name in positive else 'of 0 or more'}, got {value!r}")
        if self.engage.mode != "plunge":
            raise ValueError(f"the engage is '{self.engage.mode}': the mission flies the plunge only (a sweep's crossing is not flown yet)")
        if not isinstance(self.land_after, bool):
            raise ValueError(f"land_after must be true or false, got {self.land_after!r}")
        if not isinstance(self.position_step_guard, bool):
            raise ValueError(f"position_step_guard must be true or false, got {self.position_step_guard!r}")
        if isinstance(self.max_attempts, bool) or not isinstance(self.max_attempts, int) or self.max_attempts < 1:
            raise ValueError(f"max_attempts must be a whole number of 1 or more, got {self.max_attempts!r}")
        if not self.approach_height_m > self.centre_above_handle_m + self.hook_below_m + self.handle_up_m:
            raise ValueError("approach_height_m must be above the height CENTRE holds (centre_above_handle_m and the hook and the handle)")
        if self.carry_speed_mps != capped_speed(grip.CARRY_PHASE, self.carry_speed_mps) or self.search_speed_mps != capped_speed("survey", self.search_speed_mps):
            raise ValueError(f"carry_speed_mps {self.carry_speed_mps:g} or search_speed_mps {self.search_speed_mps:g} is over its phase's speed cap")
        if self.carry_height_m <= self.hook_below_m + self.suspension_length_m:
            raise ValueError("carry_height_m must clear the ground with the bucket hanging: above hook_below_m and suspension_length_m")


@dataclass(frozen=True)
class Target:
    """The estimator's track of the bucket (or of the X), as the mission reads it."""

    e: float
    n: float
    sigma_m: float
    age_s: float  # since the frame of its last hit
    confirmed: bool
    is_bucket: bool = True  # the bucket's own track (the handle is on it); false: the X's, good for finding and centring only


@dataclass(frozen=True)
class FrameStep:
    """What the position step guard says of the local frame this tick (position_step.StepState, less what the mission
    keeps to itself: a frame that can no longer be followed is given to the flight as no position)."""

    shift: Tuple[float, float] = (0.0, 0.0)  # east and north the frame has moved, in all, since the executor began
    hold: bool = False  # a step is being followed, or was until less than a second ago
    steps: int = 0  # steps followed since the executor began


@dataclass(frozen=True)
class Readings:
    now_s: float
    e: Optional[float] = None  # the vehicle in the local frame
    n: Optional[float] = None
    up: Optional[float] = None
    yaw_rad: Optional[float] = None
    agl_m: Optional[float] = None  # height above the ground
    agl_from_rangefinder: bool = False
    range_age_s: Optional[float] = None  # the rangefinder's newest reading's age
    throttle: Optional[float] = None  # 0 to 1
    throttle_age_s: Optional[float] = None
    landed: Optional[bool] = None
    landed_age_s: Optional[float] = None
    fix: Optional[Tuple[float, float]] = None  # a usable GPS fix now: latitude, longitude
    homing: Optional[back.HomingFix] = None  # the return point as a home marker or the takeoff's keyframes show it now (REC-7b), when the flag is on and it is seen
    gps_trusted: Optional[bool] = None  # the GPS health monitor's word (REC-6): False is UNTRUSTED. None: no monitor, and a fix is trusted as before
    home_up_m: Optional[float] = None  # home's height in the local frame (the local height less the height above home)
    pickup_en: Optional[Tuple[float, float]] = None  # the pickup's coordinates in the local frame, once they can be placed
    target: Optional[Target] = None
    ack: Optional[grip.Ack] = None  # the newest answer to a gripper command
    mode: Optional[str] = None  # the flight controller's mode, for seeing that a landing asked for was taken
    boundary: Optional[Tuple[Tuple[float, float], ...]] = None  # the flight boundary's corners in the local frame, when one is given
    step: Optional[FrameStep] = None  # the position step guard's word, with its flag on; None: no guard
    lean_en: Optional[Tuple[float, float]] = None  # with the guard: the horizontal acceleration the vehicle's attitude gives it now (east, north, m/s/s)
    velocity_en: Optional[Tuple[float, float]] = None  # with the guard: the reported velocity (east, north, m/s)


@dataclass(frozen=True)
class Command:
    status: str = RUNNING
    frame: Optional[str] = None  # LOCAL: fly to e, n, up. GLOBAL: to lat, lon at `alt` above home. None: no setpoint
    e: float = 0.0
    n: float = 0.0
    up: float = 0.0
    lat: float = 0.0
    lon: float = 0.0
    alt: float = 0.0
    gripper: Optional[str] = None  # CLOSE or OPEN, on the one tick it is commanded
    attempt: int = 0  # the number its acknowledgement must carry
    mode: Optional[str] = None  # LAND, on the tick it is asked for
    reason: str = ""
    stand: bool = False  # with no frame, after a hold's attitude: a zero velocity this tick, so that no attitude is left standing (RecoveryFlight.update)
    lean: Optional[Tuple[float, float]] = None  # with LOCAL, in a hold for a step while the frame is moving fast: no position setpoint this tick, but an attitude that leans for this horizontal acceleration (east, north, m/s/s), with no climb


def _standing_lean(ticks) -> Optional[tuple]:
    """The lean of standing still, from the (lean, velocity) of the ticks before a step; or None, and the hold is level.

    A lean is the lean of standing still (the wind's) only if the vehicle was slow (STEP_TRIM_MAX_MPS) and steady
    (STEP_TRIM_STEADY_MPS) on every one of those ticks. The lean of speeding up, kept through a hold, flies the vehicle
    on at the speed where the damping meets it: 2.2 m/s for the 2.5 s of a hold in TRANSIT, in a flight in the sim."""
    if not ticks:
        return None
    count = len(ticks)
    mean = (sum(velocity[0] for _, velocity in ticks) / count, sum(velocity[1] for _, velocity in ticks) / count)
    for _, velocity in ticks:
        if math.hypot(*velocity) > STEP_TRIM_MAX_MPS or math.hypot(velocity[0] - mean[0], velocity[1] - mean[1]) > STEP_TRIM_STEADY_MPS:
            return None
    return (sum(lean[0] for lean, _ in ticks) / count, sum(lean[1] for lean, _ in ticks) / count)


class RecoveryFlight:
    def __init__(self, plan: Plan) -> None:
        self.plan = plan
        self.state = CHECKS
        self.attempts = 0  # descents onto the handle begun
        self.reason = ""  # why it failed, or the last thing worth saying
        self.transitions: List[str] = [CHECKS]
        self.global_setpoints = 0
        self.released = False
        self.gripper_has_closed = False  # at any time in this mission: from then on a failure's abort is a landing
        self._rtl_can_be_flown = not plan.gps_untrusted  # a pose and a GPS fix, in a mission that trusts GPS
        self._position_missing_s: Optional[float] = None  # when a pose or a fix was last missing
        self._started_s: Optional[float] = None
        self._state_since_s = 0.0
        self._last_s: Optional[float] = None
        self._cmd: Optional[Tuple[float, float, float]] = None  # the commanded point in the local frame
        self._pickup: Optional[Tuple[float, float]] = None
        self._takeoff: Optional[back.Anchor] = None
        self._last_target: Optional[Target] = None
        self._target_seen_s: Optional[float] = None
        self._search_index = 0
        self._search_centre: Optional[Tuple[float, float]] = None
        self._centred_since_s: Optional[float] = None
        self._cone = cone_rule.ConeDescent(plan.capture_half_width_m)
        self._engage = grip.Engage(plan.engage)
        self._attach = grip.AttachCheck(plan.vehicle_kg, plan.load_kg)
        self._watch: Optional[grip.LoadWatch] = None
        self._set_down: Optional[back.SetDown] = None
        self._touch_range_m: Optional[float] = None
        self._lift_to_agl: Optional[float] = None
        self._leg: Any = None
        self._leg_start: Optional[back.Anchor] = None
        self._leg_goal: Optional[back.ReturnGoal] = None
        self.homed: Optional[Tuple[float, float]] = None  # the place taken for the return point from homing fixes (REC-7b), while one is
        self.homing_takes = 0
        self._homing_seen_s = 0.0  # when a fix last agreed with the place taken
        self._homing_candidate: Optional[Tuple[float, float, float, float]] = None  # (east, north, since, last) of a place fixes are agreeing on
        self._homing_off = False  # too many changes of the way back by homing: none for the rest of it
        self._homing_leg_changes = 0
        self._homing_wait_since: Optional[float] = None  # arrived at the coordinates and waiting for a place to be taken
        self._leg_since_s = 0.0
        self._flown_untrusted_m = 0.0
        self._previous_en: Optional[Tuple[float, float]] = None
        self._lost_top_since_s: Optional[float] = None
        self._landing = False
        self._clear_goal: Optional[Tuple[float, float, float]] = None
        self._verify_since_s: Optional[float] = None
        self._closed_attempt: Optional[int] = None  # the engage attempt whose gripper close has been commanded
        self._no_position_since_s: Optional[float] = None
        self._land_asked_s: Optional[float] = None
        self._land_seen = False
        self._fault_since_s: Optional[float] = None
        self._fail_reason = ""
        self._retreat_goal: Optional[Tuple[float, float]] = None
        self._legs = 0
        # The position step guard. All of it stays as it is here with the flag off.
        self.stepped = False  # the local frame has stepped at some time: no global setpoint and no RTL from then on
        self.held_s = 0.0  # held for steps, in all: the mission's clock stood still for it
        self._shift = (0.0, 0.0)  # how far everything held in the local frame has been moved
        self._holding_step = False
        self._lean_window: List[Tuple[float, Tuple[float, float]]] = []  # the vehicle's lean over the last second, outside a hold
        self._lean_trim: Optional[Tuple[float, float]] = None  # the lean a hold keeps: the one of the second before its step
        self._leaning = False  # the hold's setpoint is an attitude now
        self._lean_out = False  # the last command sent was a hold's attitude
        self._lean_used_s = 0.0
        self._frame_still_s = 0.0
        self._frame_given_up = False  # held STEP_HOLD_LIMIT_S in all: no position for the rest of the mission

    # --- small helpers -----------------------------------------------------------------

    def _to(self, state: str, now: float, why: str = "") -> None:
        self.state = state
        self._state_since_s = now
        self.transitions.append(state)
        if why:
            self.reason = why

    def _fail(self, now: float, why: str) -> Command:
        self._to(FAILED, now, why)
        return Command(FAILURE, reason=why)

    def abort_mode(self) -> str:
        """What a failure of the sequence should ask the flight controller for now: RTL or LAND (recovery_return,
        "Abort"). A mission that has failed keeps the answer of the tick it failed on."""
        return back.abort_mode(self.gripper_has_closed, self._rtl_can_be_flown)

    def _fault(self, now: float, why: str) -> None:
        """With the bucket on the hook (or not known to be off it): nothing is let go; land with it."""
        self._fault_since_s = now
        self._to(CARRYING_FAULT, now, why)

    def _closed(self) -> bool:
        """The gripper has been told to close in this attempt, and the attach check has not said the hook is empty."""
        return self._closed_attempt is not None and self._engage.attempt == self._closed_attempt

    def _give_up(self, r: Readings, now: float, why: str) -> Command:
        """Fail from where the mission is: with the gripper closed, land with whatever is on it; over the bucket,
        retreat first; otherwise fail on the spot."""
        if self._over_the_released_bucket() and self.state != RETREAT:
            self._fail_reason = why  # (with a height or without one: what follows the failure is a landing)
            self._to(RETREAT, now, why)
            return self._local(self._cmd[0], self._cmd[1], max(self._cmd[2], r.up))
        if self.state in (ENGAGE, LIFT, VERIFY_ATTACH) and self._closed():
            self._fault(now, why + " (the gripper is closed: nothing is let go)")
            return self._carrying_fault(r, now, self.reason)
        if self.state in OVER_BUCKET and r.agl_m is not None and r.e is not None:
            self._fail_reason, self._retreat_goal = why, None
            self._to(RETREAT, now, why)
            return self._hold(r)
        return self._fail(now, why)

    def _over_the_released_bucket(self) -> bool:
        """The bucket has been let go and the vehicle has not yet climbed and moved to the side of it."""
        return self.released and self.state in (SET_DOWN, CLEAR, RETREAT)

    def _land(self, r: Readings, now: float, reason: str = "") -> Command:
        """The flight controller's own landing, asked for now and again every LAND_RETRY_S until its mode is seen."""
        self._landing = True
        self._land_seen = self._land_seen or r.mode == LAND
        # Once LAND has been the mode it is not asked for again: a pilot who then takes the vehicle out of it is not fought.
        if not self._land_seen and (self._land_asked_s is None or now - self._land_asked_s >= LAND_RETRY_S):
            self._land_asked_s = now
            return Command(RUNNING, mode=LAND, reason=reason)
        return Command(RUNNING, reason=reason)

    def _inside(self, r: Readings, point: Tuple[float, float]) -> bool:
        """Whether a place is GEOFENCE_MARGIN_M inside the flight boundary. True when no boundary is given."""
        if not r.boundary:
            return True
        corners = list(r.boundary)
        inside, nearest = False, math.inf
        for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1]):
            if (ay > point[1]) != (by > point[1]) and point[0] < ax + (bx - ax) * (point[1] - ay) / (by - ay):
                inside = not inside
            length2 = (bx - ax) ** 2 + (by - ay) ** 2
            share = 0.0 if length2 <= 0.0 else max(0.0, min(1.0, ((point[0] - ax) * (bx - ax) + (point[1] - ay) * (by - ay)) / length2))
            nearest = min(nearest, math.hypot(point[0] - (ax + share * (bx - ax)), point[1] - (ay + share * (by - ay))))
        return inside and nearest >= GEOFENCE_MARGIN_M

    def _may_descend(self, r: Readings) -> bool:
        """Coming down outside the cone needs a confirmed track of this moment (the repo's rule for any descent)."""
        return r.target is not None and r.target.confirmed and r.target.age_s <= cone_rule.MAX_TRACK_AGE_S

    def _lower_only_on_a_track(self, r: Readings, up: float) -> float:
        now_up = self._cmd[2] if self._cmd is not None else r.up
        return up if up >= now_up or self._may_descend(r) else now_up

    def _low_height(self, r: Readings) -> Optional[float]:
        """The height above the ground for work near it: the rangefinder's, from a fresh reading, or none. A height
        above home is not the ground's, and nothing is lowered onto a handle by it."""
        return r.agl_m if r.agl_from_rangefinder and grip._fresh(r.range_age_s, LOW_HEIGHT_MAX_AGE_S) else None

    def _hold(self, r: Readings, reason: str = "") -> Command:
        if self._cmd is None:
            self._cmd = (r.e, r.n, r.up)
        return Command(RUNNING, LOCAL, *self._cmd, reason=reason)

    def _local(self, e: float, n: float, up: float, reason: str = "") -> Command:
        self._cmd = (e, n, up)
        return Command(RUNNING, LOCAL, e, n, up, reason=reason)

    def _up_for(self, r: Readings, agl_wanted_m: float) -> float:
        """The local height at which the vehicle is `agl_wanted_m` above the ground it is over."""
        return r.up + (agl_wanted_m - r.agl_m)

    def _walk(self, r: Readings, e: float, n: float, speed_mps: float, dt: float) -> Tuple[float, float]:
        """The commanded place moved toward a goal at a speed (from where it was commanded, not from the vehicle)."""
        from_e, from_n = (self._cmd[0], self._cmd[1]) if self._cmd is not None else (r.e, r.n)
        distance = math.hypot(e - from_e, n - from_n)
        step = speed_mps * dt
        if distance <= step or distance <= 0.0:
            return e, n
        return from_e + (e - from_e) * step / distance, from_n + (n - from_n) * step / distance

    def _climb_toward(self, r: Readings, up_goal: float, rate_mps: float, dt: float) -> float:
        """The commanded height walked toward a goal at a rate."""
        now_up = self._cmd[2] if self._cmd is not None else r.up
        step = rate_mps * dt
        return up_goal if abs(up_goal - now_up) <= step else now_up + math.copysign(step, up_goal - now_up)

    def _over_handle(self, r: Readings, target: Target) -> Tuple[float, float]:
        """Where the vehicle's origin belongs for the hook to be over the handle."""
        forward, left = self.plan.hook_forward_left_m
        return (target.e - (forward * math.cos(r.yaw_rad) - left * math.sin(r.yaw_rad)), target.n - (forward * math.sin(r.yaw_rad) + left * math.cos(r.yaw_rad)))

    def _hook_height(self, r: Readings) -> Optional[float]:
        return cone_rule.hook_height_above_handle_m(self._low_height(r), self.plan.hook_below_m, self.plan.handle_up_m)

    def _centre_agl(self) -> float:
        return self.plan.centre_above_handle_m + self.plan.hook_below_m + self.plan.handle_up_m

    def _trusted(self, r: Readings) -> bool:
        return not self.plan.gps_untrusted and r.fix is not None and r.gps_trusted is not False

    # --- one tick ----------------------------------------------------------------------

    def update(self, r: Readings) -> Command:
        command = self._tick(r)
        if self.plan.position_step_guard:
            # An attitude is never left standing. Wherever a tick commands no setpoint of its own ("the last setpoint
            # stands": no position, or the frame given up) and the last one sent was a hold's attitude, a zero velocity
            # goes out in its place, once: the flight controller then holds the vehicle where it has it, by its own
            # estimate, where the attitude would have been flown open-loop for as long as nothing replaced it.
            if self._lean_out and command.lean is None and command.frame is None and command.mode is None and command.status == RUNNING:
                command = replace(command, stand=True)
            self._lean_out = command.lean is not None
        return command

    def _tick(self, r: Readings) -> Command:
        now = float(r.now_s)
        guarded = self.plan.position_step_guard and r.step is not None
        frame_moved_m = 0.0
        if self.plan.position_step_guard:
            now -= self.held_s  # the mission's clock: it stood still through every hold for a step
        if guarded:
            frame_moved_m = self._follow_frame(r.step)
            self._frame_given_up = self._frame_given_up or self.held_s >= STEP_HOLD_LIMIT_S
            if self._frame_given_up:
                r = replace(r, e=None, n=None, up=None, yaw_rad=None)  # a frame that keeps stepping: no position, from here on
            if not r.step.hold or r.e is None:
                if self._holding_step:
                    # A hold has just ended: the clock moves on by HOLD_GAP_S, so that every rule that looks for a break in
                    # its watching sees one. The two that do not look (the second centred over the handle before the
                    # cone, and the second of fixes agreeing on a place for homing) begin again.
                    self.held_s -= HOLD_GAP_S
                    now += HOLD_GAP_S
                    self._centred_since_s = self._homing_candidate = None
                self._holding_step = self._leaning = False
                self._lean_window = [item for item in self._lean_window if r.now_s - item[0] <= STEP_TRIM_S]
                if r.lean_en is not None and r.velocity_en is not None:
                    self._lean_window.append((float(r.now_s), r.lean_en, r.velocity_en))
        if self._started_s is None:
            self._started_s = self._state_since_s = now
        last_s = self._last_s
        dt = 0.0 if self._last_s is None else min(MAX_TICK_S, max(0.0, now - self._last_s))
        self._last_s = now
        if self.state == SET_DOWN and self._set_down.phase == back.RELEASE and isinstance(r.ack, grip.Ack) and r.ack.attempt == self._set_down.attempt and r.ack.result == grip.ACK_OK:
            # The gripper has opened, whatever else this tick brings. (An open never answered is not known to be a
            # release: the bucket may be on the hook, and is landed with, not lifted with an open on its way.)
            self.released = True
        if self.state == COMPLETE:
            return Command(SUCCESS)
        if self.state == FAILED:
            return Command(FAILURE, reason=self.reason)
        # RTL can be flown with a pose and a GPS fix, in a mission that trusts GPS. Lost on the tick either is
        # missing; back only when both have been there for RTL_AGAIN_AFTER_S, so a fix that comes and goes does not
        # flip the abort (and its log line) twenty times a second.
        if self.plan.gps_untrusted or r.fix is None or r.gps_trusted is False or None in (r.e, r.n, r.up) or self.stepped:
            # (after a step of the local frame the flight controller's home is in coordinates that moved: never RTL again)
            self._position_missing_s, self._rtl_can_be_flown = now, False
        elif self._position_missing_s is None or now - self._position_missing_s >= RTL_AGAIN_AFTER_S:
            self._rtl_can_be_flown = True
        if r.e is None or r.n is None or r.up is None or r.yaw_rad is None:
            if self.state == CHECKS and now - self._started_s < CHECKS_S:
                return Command(RUNNING, reason="waiting for a position")
            self._no_position_since_s = self._no_position_since_s if self._no_position_since_s is not None else now
            if self.state != CHECKS and now - self._no_position_since_s < NO_POSITION_S:
                return Command(RUNNING, reason="no position this tick: the last setpoint stands")
            if self._over_the_released_bucket():
                # A failure here is a landing on the bucket: the last setpoint stands for as long as a retreat may last.
                if self.state != RETREAT:
                    self._fail_reason = "no position from the flight controller"
                    self._to(RETREAT, now, self._fail_reason)
                if now - self._state_since_s >= STATE_LIMIT_S[RETREAT]:
                    return self._fail(now, self._fail_reason)
                return Command(RUNNING, reason="no position over the bucket just set down: the last setpoint stands")
            if self.state in CARRYING or self._closed():
                return self._carrying_fault(r, now, "no position")
            return self._fail(now, "no position from the flight controller")
        if self._over_the_released_bucket() and self._no_position_since_s is not None and now - self._no_position_since_s >= NO_POSITION_S:
            # Back after a second or more, perhaps in a frame that has moved: up and to the side from where it is now.
            self._cmd, self._clear_goal = (r.e, r.n, r.up), None
        self._no_position_since_s = None
        if self._previous_en is not None and not self._trusted(r):
            self._flown_untrusted_m += math.hypot(r.e - self._previous_en[0], r.n - self._previous_en[1])
        elif self._trusted(r):
            self._flown_untrusted_m = 0.0
        self._previous_en = (r.e, r.n)
        if r.target is not None:
            self._last_target, self._target_seen_s = r.target, now
        if guarded and r.step.hold:
            return self._hold_for_step(r, now, last_s, frame_moved_m)
        if self._watch is not None and self.state in (CLIMB, RETURN):
            if self._watch.update(r.throttle, now, r.throttle_age_s):
                return self._fail(now, "the throttle fell back to the empty hover's on the way: the bucket was lost")

        carrying = self.state in CARRYING
        limit = STATE_LIMIT_S.get(self.state)
        since = self._state_since_s
        if self.state == RETURN and self._leg_goal is not None:
            limit, since = self._leg_duration() + LEG_SLACK_S, self._leg_since_s  # (each leg has its own time)
        if self.state == SEARCH:
            limit = self._search_length_m() / self.plan.search_speed_mps + LEG_SLACK_S + 60.0
        out_of_time = now - self._started_s >= self.plan.time_budget_s
        if self.held_s:
            out_of_time = now + self.held_s - self._started_s >= self.plan.time_budget_s  # the budget is the mission's whole time, held or not
        outstayed = limit is not None and now - since >= limit
        if self.state not in (CARRYING_FAULT, CHECKS) and (outstayed or (out_of_time and not carrying and self.state not in (RETREAT, LANDING))):
            why = f"{self.state} lasted over {limit:g} s" if outstayed else f"the time budget of {self.plan.time_budget_s:g} s ran out in {self.state}"
            if carrying and not self.released:
                self._fault(now, why)
            elif self.state == RETREAT:
                return self._fail(now, self._fail_reason)
            else:
                return self._give_up(r, now, why)

        handler = {
            CHECKS: self._checks, TRANSIT: self._transit, ACQUIRE: self._acquire, SEARCH: self._search, APPROACH: self._approach, CENTRE: self._centre,
            CONE_DESCENT: self._cone_descent, ENGAGE: self._engaging, LIFT: self._lift, VERIFY_ATTACH: self._verify, CLIMB: self._climb, RETURN: self._return,
            SET_DOWN: self._setting_down, CLEAR: self._clear, LANDING: self._landing_beside, RETREAT: self._retreating, ABORT_CLIMB: self._abort_climb, LOST_TARGET: self._lost, CARRYING_FAULT: self._carrying_fault,
        }[self.state]  # fmt: skip
        if self.state == CARRYING_FAULT:
            return self._carrying_fault(r, now, self.reason)
        command = handler(r, now, dt)
        if command.frame == GLOBAL:
            self.global_setpoints += 1
        return command

    # --- the local frame steps (flag position_step_guard) ---------------------------------

    def _follow_frame(self, step: FrameStep) -> float:
        """Move everything held in the local frame by what the frame has moved since the last tick. Returns how far that was."""
        if step.steps:
            self.stepped = True  # (a step followed before this mission began counts: the coordinates had moved by then)
        east, north = float(step.shift[0]) - self._shift[0], float(step.shift[1]) - self._shift[1]
        if east == 0.0 and north == 0.0:
            return 0.0
        self._shift, self.stepped = (float(step.shift[0]), float(step.shift[1])), True

        def moved(point: Any) -> Any:
            return None if point is None else (point[0] + east, point[1] + north, *point[2:])

        def placed(thing: Any) -> Any:  # an Anchor, a ReturnGoal or a Target: its latitude and longitude, if any, stay as they were taken
            return None if thing is None else replace(thing, e=thing.e + east, n=thing.n + north)

        self._cmd, self._pickup, self._search_centre = moved(self._cmd), moved(self._pickup), moved(self._search_centre)
        self._retreat_goal, self._clear_goal, self._previous_en = moved(self._retreat_goal), moved(self._clear_goal), moved(self._previous_en)
        self.homed, self._homing_candidate = moved(self.homed), moved(self._homing_candidate)
        self._takeoff, self._leg_start, self._leg_goal, self._last_target = placed(self._takeoff), placed(self._leg_start), placed(self._leg_goal), placed(self._last_target)
        return math.hypot(east, north)

    def _hold_for_step(self, r: Readings, now: float, last_s: Optional[float], frame_moved_m: float) -> Command:
        """A step of the local frame is being followed, or was until less than a second ago: hold. No descent, no
        gripper command, no change of state, and no state's time runs.

        The hold is where the vehicle is when it begins, and that point moves with the frame.

        While the frame is moving fast (more than STEP_MOVING_M since the last tick) the hold does not use the
        horizontal position at all. A slide of the frame carries no reset the flight controller is told of, so its
        position controller sees the vehicle sliding away from a target it can only move at the vehicle's own speed
        and acceleration, and chases it (1.4 m in the flights of 26 December). So the setpoint is then an attitude
        (Guided's angle target, which runs no horizontal position control; no climb): the lean the vehicle had in
        the second before the step, which is what was holding it still against the wind, with a small damping on
        the reported velocity, which stays honest through a step. The lean is bounded (STEP_LEAN_MAX_DEG) and so is
        its time (STEP_LEAN_LIMIT_S in one hold). The position controller is given back once: when the frame has
        not moved fast for STEP_STILL_S and the vehicle is near still, the setpoint is the point where the vehicle
        then is. Coming from the attitude target, the flight controller starts its position controller from the
        vehicle's own position, velocity and lean (AC_PosControl::init_xy_controller, with the controller not
        active).

        It is NOT done by changing between a position and a velocity setpoint: each such change starts the position
        controller again while it is active, which keeps its acceleration target and zeroes its velocity error, and
        ten of those a second accelerate the vehicle without limit. That hold was flown on 27 December 2026 and
        crashed the sim vehicle in a slide (docs/results/2026-12-27-position-step-guard.md).

        The lean kept is the mean of that second's, and only if the vehicle was slow and steady on every tick of it
        (_standing_lean). If it was not the attitude is level, and with no velocity it is not damped and is not given
        back before its time is spent: any position setpoint while the frame slides is
        chased (1.6 m at 2.3 m/s in the closed-loop model, with the point moved as fast as the mission can move it),
        and a second of level flight is not.

        The flight controller's own landing is not commanded over, and cannot be held: it is asked for again if it
        was not taken (as at any other time, and on the running clock), and nothing else is done: no gripper command
        and no change of state until the hold is over.

        A track not seen while held grows old by the time held: it is not flown on afterwards as if just seen.
        """
        why = "the local position stepped: holding while the step is followed, and a second more"
        if self._landing or self.state in (LANDING, CARRYING_FAULT):
            return Command(RUNNING, mode=self._land(r, now, why).mode, reason=why)
        tick_s = 0.0 if last_s is None else max(0.0, now - last_s)
        if last_s is not None:
            self.held_s += now - last_s
            self._last_s = last_s
            if r.target is None and self._target_seen_s is not None:
                self._target_seen_s -= now - last_s
        if not self._holding_step:
            self._holding_step, self._cmd = True, (r.e, r.n, r.up)
            self._lean_trim = _standing_lean([item[1:] for item in self._lean_window if 0.0 <= r.now_s - item[0] <= STEP_TRIM_S + 0.25])
            self._leaning, self._lean_used_s, self._frame_still_s = False, 0.0, 0.0
        moving = frame_moved_m > STEP_MOVING_M
        self._frame_still_s = 0.0 if moving else self._frame_still_s + tick_s
        may_lean = self._lean_used_s < STEP_LEAN_LIMIT_S
        if moving and may_lean:
            self._leaning = True
        if self._leaning:
            trim, velocity = self._lean_trim or (0.0, 0.0), r.velocity_en or (0.0, 0.0)
            near_still = r.velocity_en is not None and math.hypot(*r.velocity_en) <= STEP_HANDBACK_MPS  # (not known is not still)
            if may_lean and not (self._frame_still_s >= STEP_STILL_S and near_still):
                self._lean_used_s += tick_s
                east = trim[0] - STEP_DAMPING_PER_S * velocity[0]
                north = trim[1] - STEP_DAMPING_PER_S * velocity[1]
                most, size = grip.GRAVITY_MPS2 * math.tan(math.radians(STEP_LEAN_MAX_DEG)), math.hypot(east, north)
                if size > most:
                    east, north = east * most / size, north * most / size
                return Command(RUNNING, LOCAL, *self._cmd, reason=why, lean=(east, north))
            # The position controller is given back, here, where the vehicle is.
            self._leaning, self._cmd = False, (r.e, r.n, r.up)
        return Command(RUNNING, LOCAL, *self._cmd, reason=why)

    # --- out to the bucket -------------------------------------------------------------

    def _checks(self, r: Readings, now: float, dt: float) -> Command:
        if self._takeoff is None:
            # Where the mission begins is over the takeoff point: its place in both frames, for the way back.
            fix = r.fix if self._trusted(r) and not self.stepped else None  # (after a step the latitude and longitude are in coordinates that moved)
            self._takeoff = back.Anchor(r.e, r.n, *(fix or (None, None)))
        elif not self._takeoff.has_global and self._trusted(r) and not self.stepped:
            self._takeoff = back.Anchor(self._takeoff.e, self._takeoff.n, *r.fix)
        if r.pickup_en is not None and r.agl_m is not None:
            away = math.hypot(r.pickup_en[0] - r.e, r.pickup_en[1] - r.n)
            if away > MAX_PICKUP_DISTANCE_M:
                return self._fail(now, f"the pickup's coordinates are {away:.0f} m from the vehicle, over the {MAX_PICKUP_DISTANCE_M:g} m a pickup may be: not flown to")
            if not self._inside(r, (r.pickup_en[0], r.pickup_en[1])):
                return self._fail(now, f"the pickup's coordinates are not {GEOFENCE_MARGIN_M:g} m inside the flight boundary: not flown to")
            self._pickup = (float(r.pickup_en[0]), float(r.pickup_en[1]))
            self._search_centre = self._pickup
            self._to(TRANSIT, now)
            return self._hold(r)
        if now - self._started_s >= CHECKS_S:
            return self._fail(now, "no height above the ground" if r.agl_m is None else "the pickup's coordinates could not be placed in the local frame (no GPS fix with a position)")
        return self._hold(r, "waiting for a height and the pickup's place")

    def _need_height(self, r: Readings, now: float) -> Optional[Command]:
        if r.agl_m is not None:
            return None
        return self._hold(r, "no height above the ground: holding")

    def _seen(self, r: Readings) -> Optional[Target]:
        """A confirmed track of this tick."""
        return r.target if r.target is not None and r.target.confirmed else None

    def _transit(self, r: Readings, now: float, dt: float) -> Command:
        blind = self._need_height(r, now)
        if blind is not None:
            return blind
        up = self._up_for(r, self.plan.transit_height_m)
        if math.hypot(r.e - self._pickup[0], r.n - self._pickup[1]) <= ARRIVE_M and abs(r.agl_m - self.plan.transit_height_m) <= 2.0 * HEIGHT_M:
            self._to(ACQUIRE, now)
        return self._local(self._pickup[0], self._pickup[1], up)

    def _acquire(self, r: Readings, now: float, dt: float) -> Command:
        if self._seen(r) is not None:
            self._to(APPROACH, now)
            return self._hold(r)
        if now - self._state_since_s >= ACQUIRE_S:
            if not self.plan.search_waypoints:
                return self._fail(now, "no track of the bucket or the X over the pickup's coordinates, and no search is planned")
            self._search_index = 0
            self._to(SEARCH, now, "nothing seen over the pickup's coordinates: searching")
        return self._hold(r)

    def _search_length_m(self) -> float:
        points = [(0.0, 0.0), *self.plan.search_waypoints]
        return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))

    def _search(self, r: Readings, now: float, dt: float) -> Command:
        if self._seen(r) is not None:
            self._to(APPROACH, now)
            return self._hold(r)
        blind = self._need_height(r, now)
        if blind is not None:
            return blind
        while self._search_index < len(self.plan.search_waypoints):
            east, north = self.plan.search_waypoints[self._search_index]
            if self._inside(r, (self._search_centre[0] + east, self._search_centre[1] + north)):
                break
            self._search_index += 1  # a corner of the square outside the flight boundary is not flown to
        if self._search_index >= len(self.plan.search_waypoints):
            return self._fail(now, "the search ended with no track of the bucket or the X")
        east, north = self.plan.search_waypoints[self._search_index]
        goal = (self._search_centre[0] + east, self._search_centre[1] + north)
        if math.hypot(r.e - goal[0], r.n - goal[1]) <= ARRIVE_M:
            self._search_index += 1
        e, n = self._walk(r, goal[0], goal[1], self.plan.search_speed_mps, dt)
        return self._local(e, n, self._climb_toward(r, self._up_for(r, self.plan.search_height_m), 2.0, dt) if dt else r.up)

    def _track(self, r: Readings, now: float) -> Optional[Target]:
        """The track to fly on outside the cone: this tick's, or the last one for TRACK_GONE_S."""
        if r.target is not None:
            return r.target
        if self._last_target is not None and self._target_seen_s is not None and now - self._target_seen_s < TRACK_GONE_S:
            return self._last_target
        return None

    def _approach(self, r: Readings, now: float, dt: float) -> Command:
        target = self._track(r, now)
        if target is None:
            self._to(LOST_TARGET, now, "the track went during the approach")
            return self._hold(r)
        blind = self._need_height(r, now)
        if blind is not None:
            return blind
        over = self._over_handle(r, target)
        e, n = self._walk(r, over[0], over[1], capped_speed("survey", APPROACH_SPEED_MPS), dt)
        up = self._lower_only_on_a_track(r, self._climb_toward(r, self._up_for(r, self.plan.approach_height_m), 2.0, dt))
        if math.hypot(r.e - over[0], r.n - over[1]) <= OVER_M and abs(r.agl_m - self.plan.approach_height_m) <= 2.0 * HEIGHT_M:
            self._begin_centre(now)
        return self._local(e, n, up)

    def _begin_centre(self, now: float) -> None:
        self._centred_since_s = None
        self._to(CENTRE, now)

    def _centre(self, r: Readings, now: float, dt: float) -> Command:
        target = self._track(r, now)
        if target is None:
            self._to(LOST_TARGET, now, "the track went over the bucket")
            return self._hold(r)
        blind = self._need_height(r, now)
        if blind is not None:
            return blind
        over = self._over_handle(r, target)
        e, n = self._walk(r, over[0], over[1], capped_speed("centring", 1.0), dt)
        up = self._lower_only_on_a_track(r, self._climb_toward(r, self._up_for(r, self._centre_agl()), CLIMB_RATE_MPS, dt))
        error = cone_rule.hook_error_m((target.e, target.n), (r.e, r.n), r.yaw_rad, self.plan.hook_forward_left_m)
        settled = error is not None and error <= CENTRED_M and abs(r.agl_m - self._centre_agl()) <= HEIGHT_M and target.confirmed and target.age_s <= cone_rule.MAX_TRACK_AGE_S
        if not settled:
            self._centred_since_s = None
        else:
            self._centred_since_s = self._centred_since_s if self._centred_since_s is not None else now
            if self._attach.baseline_throttle is None or self.attempts == 0:
                self._attach.baseline_sample(r.throttle, now, r.throttle_age_s)  # the empty hover, before the grab
            if now - self._centred_since_s >= CENTRED_S:
                if self.attempts >= self.plan.max_attempts:
                    return self._give_up(r, now, f"{self.plan.max_attempts} descents onto the handle did not take the bucket")
                self.attempts += 1
                self._cone.reset()
                self._engage.reset()
                self._to(CONE_DESCENT, now)
        return self._local(e, n, up)

    def _cone_descent(self, r: Readings, now: float, dt: float) -> Command:
        target = r.target if r.target is not None and r.target.is_bucket else None  # the handle is on the bucket, not on the X
        hook_height = self._hook_height(r)
        error = None if target is None else cone_rule.hook_error_m((target.e, target.n), (r.e, r.n), r.yaw_rad, self.plan.hook_forward_left_m)
        age = None if target is None or not target.confirmed else target.age_s
        answer = self._cone.update(hook_height, error, age, now)
        if answer.action == cone_rule.LOST:
            self._to(LOST_TARGET, now, f"the cone lost the handle ({answer.reason})")
            return self._hold(r)
        if answer.action == cone_rule.ABORT:
            self._to(ABORT_CLIMB, now, f"the cone gave the descent up ({answer.reason})")
            return self._hold(r)
        e, n = (self._cmd[0], self._cmd[1]) if self._cmd is not None else (r.e, r.n)
        if target is not None:
            over = self._over_handle(r, target)
            e, n = self._walk(r, over[0], over[1], capped_speed("centring", 1.0), dt)
        up = self._cmd[2] if self._cmd is not None else r.up
        if answer.action == cone_rule.DESCEND:
            if hook_height is not None and hook_height <= ENGAGE_BELOW_M:
                self._to(ENGAGE, now)
                return self._local(e, n, up)
            up -= answer.rate_mps * dt
        elif answer.action == cone_rule.CLIMB:
            up += answer.rate_mps * dt
        return self._local(e, n, up, answer.reason)

    def _engaging(self, r: Readings, now: float, dt: float) -> Command:
        target = r.target if r.target is not None and r.target.is_bucket else None
        # The engage's height rests on a detection as young as the cone asks for this low: without one it is not
        # given a height, and nothing is closed or lowered on a guess.
        fresh = target is not None and target.confirmed and target.age_s <= cone_rule.MAX_DETECTION_AGE_S
        closed = self._closed()
        hook_height = self._hook_height(r) if (fresh or closed) else None
        answer = self._engage.update(hook_height, r.ack, now)
        e, n, up = self._cmd if self._cmd is not None else (r.e, r.n, r.up)
        if fresh and not closed:
            over = self._over_handle(r, target)
            e, n = self._walk(r, over[0], over[1], capped_speed("centring", 1.0), dt)
        if answer.action == grip.MOVE:
            return self._local(e, n, up - answer.rate_mps * dt)
        if answer.action == grip.CLOSE:
            self._closed_attempt = answer.attempt
            self.gripper_has_closed = True
            command = self._local(e, n, up)
            return Command(RUNNING, LOCAL, command.e, command.n, command.up, gripper=CLOSE, attempt=answer.attempt)
        if answer.action == grip.REFUSED and not closed:
            self._to(ABORT_CLIMB, now, f"the engage was refused ({answer.reason})")
            return self._local(e, n, up)
        if answer.action in (grip.ENGAGED, grip.REFUSED):
            # The gripper was told to close. Acknowledged or not, what is on the hook is now for the lift and the
            # attach check to say: a close that was refused, or never answered, may still have taken the handle.
            low = self._low_height(r)
            if low is None:
                return self._local(e, n, up, "the gripper is closed; waiting for the rangefinder's height before the lift")
            # The rangefinder's reading with the hook at the handle of the standing bucket: the height at which the
            # hanging bucket will touch the ground again, for the set-down.
            self._touch_range_m = low
            self._lift_to_agl = low + grip.lift_height_m(self.plan.suspension_length_m)
            self._to(LIFT, now, "" if answer.action == grip.ENGAGED else f"the gripper's close was not acknowledged ({answer.reason}): lifting to see what is on the hook")
        return self._local(e, n, up)

    def _lift(self, r: Readings, now: float, dt: float) -> Command:
        low = self._low_height(r)
        if low is None:
            return self._hold(r, "no rangefinder height: holding the lift")
        up = self._climb_toward(r, r.up + (self._lift_to_agl - low), LIFT_RATE_MPS, dt)
        if low >= self._lift_to_agl - 0.05:
            self._verify_since_s = now
            self._to(VERIFY_ATTACH, now)
        return self._local(self._cmd[0], self._cmd[1], up)

    def _verify(self, r: Readings, now: float, dt: float) -> Command:
        self._attach.loaded_sample(r.throttle, now, r.throttle_age_s)
        held = now - self._verify_since_s
        if held < grip.VERIFY_HOLD_S or (not self._attach.ready and held < grip.VERIFY_HOLD_S + VERIFY_EXTRA_S):
            return self._hold(r)
        verdict = self._attach.verdict()
        if not self._attach.ready:
            # The check could not be made (no fresh throttle before the grab, or in this hold): what is on the hook
            # is not known, and a hook that may hold the bucket is not flown about as if it were empty.
            self._fault(now, f"the attach check could not be made ({verdict.reason}): the bucket may be on the hook")
            return self._carrying_fault(r, now, self.reason)
        if verdict.attached:
            self._watch = grip.LoadWatch(self._attach.baseline_throttle, self._attach.loaded_throttle)
            self._to(CLIMB, now)
            return self._hold(r)
        # Not attached: back to CENTRE for another descent. The attach check starts again; the empty hover's
        # throttle stands.
        fresh = grip.AttachCheck(self.plan.vehicle_kg, self.plan.load_kg)
        fresh._baseline = list(self._attach._baseline)
        self._attach = fresh
        self._closed_attempt = None  # the hook is empty, by the throttle
        self._to(ABORT_CLIMB, now, f"not attached: {verdict.reason}")
        return self._hold(r)

    # --- side states -------------------------------------------------------------------

    def _abort_climb(self, r: Readings, now: float, dt: float) -> Command:
        blind = self._need_height(r, now)
        if blind is not None:
            return blind
        if self.attempts >= self.plan.max_attempts:
            return self._give_up(r, now, f"{self.plan.max_attempts} descents onto the handle did not take the bucket ({self.reason})")
        goal = self._up_for(r, self._centre_agl())
        up = self._climb_toward(r, goal, CLIMB_RATE_MPS, dt)
        if r.agl_m >= self._centre_agl() - HEIGHT_M:
            self._begin_centre(now)
        return self._local(self._cmd[0], self._cmd[1], max(up, self._cmd[2]) if goal >= self._cmd[2] else up)

    def _lost(self, r: Readings, now: float, dt: float) -> Command:
        if self._seen(r) is not None:
            self._lost_top_since_s = None
            if self.attempts >= self.plan.max_attempts:
                return self._give_up(r, now, f"{self.plan.max_attempts} descents onto the handle did not take the bucket ({self.reason})")
            self._to(APPROACH if r.agl_m is not None and r.agl_m > self._centre_agl() + HEIGHT_M + 1.0 else CENTRE, now)
            self._centred_since_s = None
            return self._hold(r)
        blind = self._need_height(r, now)
        if blind is not None:
            return blind
        sigma = self._last_target.sigma_m if self._last_target is not None else 1.0
        # High enough for the picture's shorter side to span three standard deviations either way, 10 m at most.
        top = min(LOST_MAX_HEIGHT_M, max(self._centre_agl(), 6.0 * sigma / self.plan.footprint_per_metre))
        if r.agl_m < top - HEIGHT_M:
            self._lost_top_since_s = None
            return self._local(self._cmd[0], self._cmd[1], self._climb_toward(r, self._up_for(r, top), CLIMB_RATE_MPS, dt))
        self._lost_top_since_s = self._lost_top_since_s if self._lost_top_since_s is not None else now
        if now - self._lost_top_since_s >= LOST_WAIT_S:
            self._lost_top_since_s = None
            if not self.plan.search_waypoints:
                return self._give_up(r, now, "the bucket was lost and no search is planned")
            if self._last_target is not None:
                self._search_centre = (self._last_target.e, self._last_target.n)
            self._search_index = 0
            self._to(SEARCH, now, "the bucket was not seen again from above: searching")
        return self._hold(r)

    def _carrying_fault(self, r: Readings, now: float, why: str) -> Command:
        if self.state != CARRYING_FAULT:
            self._fault(now, why)
        if r.landed is True and grip._fresh(r.landed_age_s, grip.LANDED_MAX_AGE_S):
            return self._fail(now, f"landed with the bucket on the hook: {self.reason}")
        if self._fault_since_s is not None and now - self._fault_since_s >= CARRY_LAND_LIMIT_S:
            return self._fail(now, f"no landing seen {CARRY_LAND_LIMIT_S:g} s after it was first asked for ({self.reason})")
        return self._land(r, now, self.reason)

    def _retreating(self, r: Readings, now: float, dt: float) -> Command:
        """Failing over the bucket with nothing on the hook: up and to the side, then the failure."""
        if self.released:
            command = self._up_and_aside(r, now, dt)
            return command if command is not None else self._fail(now, self._fail_reason)
        if r.agl_m is None:
            return self._fail(now, self._fail_reason)
        e, n = self._cmd[0], self._cmd[1]
        if self._retreat_goal is None:
            self._retreat_goal = (e + self.plan.clear_aside_m, n)
        up = self._climb_toward(r, self._up_for(r, max(self._centre_agl(), r.agl_m)), CLIMB_RATE_MPS, dt)
        if r.agl_m >= self._centre_agl() - HEIGHT_M:
            e, n = self._walk(r, self._retreat_goal[0], self._retreat_goal[1], capped_speed("centring", 1.0), dt)
            if math.hypot(r.e - self._retreat_goal[0], r.n - self._retreat_goal[1]) <= ARRIVED_BACK_M:
                return self._fail(now, self._fail_reason)
        return self._local(e, n, up)

    # --- back with the bucket ----------------------------------------------------------

    def _climb(self, r: Readings, now: float, dt: float) -> Command:
        blind = self._need_height(r, now)
        if blind is not None:
            return blind
        up = self._climb_toward(r, self._up_for(r, self.plan.carry_height_m), CLIMB_RATE_MPS, dt)
        if abs(r.agl_m - self.plan.carry_height_m) <= HEIGHT_M:
            self._leg_goal = None
            self._to(RETURN, now)
        return self._local(self._cmd[0], self._cmd[1], up)

    def _leg_duration(self) -> float:
        if self._leg is not None:
            return self._leg.duration_s
        return back.leg_length_m(self._leg_start, self._leg_goal) / self.plan.carry_speed_mps

    def _homing(self, r: Readings, expected: back.ReturnGoal, now: float) -> Optional[back.HomingFix]:
        """The homing fix the way back goes by (REC-7b), or None: the flag is off, or no place is taken (yet, or any more).

        A fix is believable when it is fresh, within HOMING_MAX_CORRECTION_M (and the drift allowed for) of where the
        return point was thought to be, and inside the flight boundary. A place is taken only when believable fixes
        have agreed on it (within HOMING_RELATCH_M) for HOMING_AGREE_S: one sighting decides nothing. The place taken
        is kept against an estimate's jitter, since every change of goal begins the way back anew. It is given up
        when a fresh fix is no longer believable (the same track has gone somewhere it cannot be), and when it has
        not been seen again for HOMING_KEEP_S on the way back; another place is taken by the same rule, and
        HOMING_MAX_TAKES places at most. recovery_return decides when the place taken becomes the goal (the last ten
        metres, never more than ten metres from the coordinates), and from SET_DOWN on nothing here is asked.
        """
        if not self.plan.homing or self._homing_off:
            return None
        fix = r.homing
        fresh = fix is not None and all(isinstance(value, (int, float)) and math.isfinite(value) for value in (fix.e, fix.n, fix.age_s)) and 0.0 <= fix.age_s <= back.HOMING_MAX_AGE_S
        if fresh:
            believable = math.hypot(fix.e - expected.e, fix.n - expected.n) <= HOMING_MAX_CORRECTION_M + expected.uncertainty_m and self._inside(r, (fix.e, fix.n))
            if not believable:
                self.homed, self._homing_candidate = None, None  # what is seen now is not where the return point can be: what it said before is not kept either
            elif self.homed is not None and math.hypot(fix.e - self.homed[0], fix.n - self.homed[1]) <= HOMING_RELATCH_M:
                self._homing_seen_s, self._homing_candidate = now, None
            else:
                candidate = self._homing_candidate  # (east, north, agreeing since, last agreed)
                if candidate is None or math.hypot(fix.e - candidate[0], fix.n - candidate[1]) > HOMING_RELATCH_M or now - candidate[3] > HOMING_GAP_S:
                    self._homing_candidate = (float(fix.e), float(fix.n), now, now)
                elif now - candidate[2] >= HOMING_AGREE_S and self.homing_takes < HOMING_MAX_TAKES:
                    self.homed, self._homing_seen_s, self._homing_candidate = (float(fix.e), float(fix.n)), now, None
                    self.homing_takes += 1
                else:
                    self._homing_candidate = (candidate[0], candidate[1], candidate[2], now)
        if self.homed is not None and now - self._homing_seen_s > HOMING_KEEP_S:
            self.homed = None
        return None if self.homed is None else back.HomingFix(self.homed[0], self.homed[1], 0.0)

    def _return(self, r: Readings, now: float, dt: float) -> Command:
        trusted = self._trusted(r) and not self.stepped  # after a step of the local frame: in the local frame only, to the return point as it was moved
        goal = back.return_goal(self.plan.return_target, gps_trusted=trusted, takeoff=self._takeoff, flown_untrusted_m=self._flown_untrusted_m, vehicle_en=(r.e, r.n))
        homing = self._homing(r, goal, now)
        if homing is not None:
            goal = back.return_goal(self.plan.return_target, gps_trusted=trusted, takeoff=self._takeoff, flown_untrusted_m=self._flown_untrusted_m, vehicle_en=(r.e, r.n), homing=homing)
        if goal.frame == GLOBAL and r.home_up_m is None:
            goal = back.return_goal(self.plan.return_target, gps_trusted=False, takeoff=self._takeoff, flown_untrusted_m=self._flown_untrusted_m, vehicle_en=(r.e, r.n), homing=homing)  # no height to give a global setpoint
        if self._leg_goal is None or goal.frame != self._leg_goal.frame or math.hypot(goal.e - self._leg_goal.e, goal.n - self._leg_goal.n) > 0.05:
            # A new leg from where the vehicle is: at the start, and whenever the goal or its frame changes. A change to or from a
            # place taken by homing has its own bound (HOMING_MAX_TAKES) and is not counted here: a marker seen must not be
            # what turns a carry into a fault.
            by_homing = self._leg_goal is not None and (goal.homing or self._leg_goal.homing)
            self._legs += 0 if by_homing else 1
            if by_homing:
                self._homing_leg_changes += 1
                if self._homing_leg_changes > HOMING_MAX_LEG_CHANGES:
                    # The goal keeps going to and from the place taken (the vehicle at the edge of the last ten metres, say): no homing for the rest.
                    self._homing_off, self.homed, self._homing_candidate = True, None, None
            if self._legs > MAX_RETURN_LEGS:
                self._fault(now, f"the way back was begun {MAX_RETURN_LEGS} times over (the goal or its frame kept changing)")
                return self._carrying_fault(r, now, self.reason)
            self._leg_start = back.Anchor(r.e, r.n, *(r.fix if goal.frame == GLOBAL else (None, None)))
            self._leg_goal, self._leg_since_s = goal, now
            length = back.leg_length_m(self._leg_start, goal)
            self._leg = grip.ShapedLeg(length, self.plan.carry_speed_mps, self.plan.pendulum_m) if self.plan.swing_shaping and length > 0.0 else None
            if goal.reason:
                self.reason = goal.reason
        length = back.leg_length_m(self._leg_start, self._leg_goal)
        elapsed = now - self._leg_since_s
        if length <= 0.0:
            share = 1.0
        elif self._leg is not None:
            share = self._leg.travelled_m(elapsed) / length
        else:
            share = min(1.0, elapsed * self.plan.carry_speed_mps / length)
        point = back.setpoint_along(self._leg_start, self._leg_goal, share)
        up = self._cmd[2] if self._cmd is not None else r.up
        if share >= 1.0 and math.hypot(r.e - self._leg_goal.e, r.n - self._leg_goal.n) <= ARRIVED_BACK_M:
            if self.plan.homing and not self._leg_goal.homing and self._homing_candidate is not None and now - self._homing_candidate[3] <= HOMING_GAP_S:
                # Arrived at the coordinates while fixes are agreeing on a place: a short wait, here, for that place to be taken or not.
                self._homing_wait_since = now if self._homing_wait_since is None else self._homing_wait_since
                if now - self._homing_wait_since <= HOMING_WAIT_S:
                    return self._local(self._leg_goal.e, self._leg_goal.n, up)
            if self._attach.baseline_throttle is None or self._attach.loaded_throttle is None or self._touch_range_m is None:
                self._fault(now, "nothing to feel the set-down by (no hover throttle from the attach check, or no height from the engage)")
                return self._carrying_fault(r, now, self.reason)
            self._set_down = back.SetDown(back.SetDownPlan(self._touch_range_m), self._attach.baseline_throttle, self._attach.loaded_throttle)
            self._to(SET_DOWN, now)
            return self._local(self._leg_goal.e, self._leg_goal.n, up)
        self._cmd = (point.e, point.n, up)
        if point.frame == GLOBAL:
            return Command(RUNNING, GLOBAL, point.e, point.n, up, point.lat, point.lon, back.global_height_m(up, r.home_up_m))
        return Command(RUNNING, LOCAL, point.e, point.n, up)

    def _setting_down(self, r: Readings, now: float, dt: float) -> Command:
        height = r.agl_m if r.agl_from_rangefinder else None
        answer = self._set_down.update(
            back.SetDownReading(now, height, r.range_age_s, r.agl_from_rangefinder, r.throttle, r.throttle_age_s, r.landed, r.landed_age_s, r.ack)
        )
        self.released = self._set_down.released
        e, n, up = self._cmd
        if answer.action == back.FAULT:
            self._fault(now, answer.reason or self._set_down.last_reason)
            return self._carrying_fault(r, now, self.reason)
        if answer.action == back.DONE:
            if self._landing:
                self._to(COMPLETE, now, "let go on the ground")
                return Command(SUCCESS, reason=self.reason)
            self._clear_goal = None
            self._to(CLEAR, now)
            return self._local(e, n, max(up, r.up))  # (the set-down's setpoint may be under the vehicle: it is not followed down)
        if answer.action == back.LAND:
            return self._land(r, now, answer.reason)
        if self._landing:
            return Command(RUNNING, gripper=OPEN if answer.open_gripper else None, attempt=answer.attempt)
        command = self._local(e, n, up + answer.rate_up_mps * dt)
        if answer.open_gripper:
            return Command(RUNNING, LOCAL, command.e, command.n, command.up, gripper=OPEN, attempt=answer.attempt)
        return command

    def _up_and_aside(self, r: Readings, now: float, dt: float) -> Optional[Command]:
        """From the bucket just set down: up clear of it, then to the side. None once there; a hold with no height."""
        blind = self._need_height(r, now)
        if blind is not None:
            return blind
        if self._clear_goal is None:
            # The height is for when the rangefinder is gone: in the local frame, up by what CENTRE's height is over the
            # set-down's. A height above home can then neither pass for clear of the bucket nor bring the vehicle down.
            self._clear_goal = (self._cmd[0] + self.plan.clear_aside_m, self._cmd[1], max(self._cmd[2], r.up) + max(0.0, self._centre_agl() - self._touch_range_m))
        east, north, goal_up = self._clear_goal
        if r.agl_from_rangefinder:
            goal_up = self._up_for(r, self._centre_agl())
        up = max(self._cmd[2], self._climb_toward(r, goal_up, CLIMB_RATE_MPS, dt))
        e, n = self._cmd[0], self._cmd[1]
        if r.up >= goal_up - HEIGHT_M:
            e, n = self._walk(r, east, north, capped_speed("centring", 1.0), dt)
            if math.hypot(r.e - east, r.n - north) <= ARRIVED_BACK_M:
                return None
        return self._local(e, n, up)

    def _clear(self, r: Readings, now: float, dt: float) -> Command:
        command = self._up_and_aside(r, now, dt)
        if command is not None:
            return command
        if self.plan.land_after:
            self._to(LANDING, now)
            return self._land(r, now)
        self._to(COMPLETE, now)
        return Command(SUCCESS)

    def _landing_beside(self, r: Readings, now: float, dt: float) -> Command:
        if r.landed is True and grip._fresh(r.landed_age_s, grip.LANDED_MAX_AGE_S):
            self._to(COMPLETE, now)
            return Command(SUCCESS)
        return self._land(r, now)


HOME_HEIGHT_TOPIC = "/mavros/global_position/rel_alt"  # std_msgs/Float64: the height above home
HOME_HEIGHT_MAX_AGE_S = 2.0


class HomeHeight:
    """Home's height in the local frame: the local height less the height above home, taken together. A global
    setpoint's height is above home; this is what turns a local height into one (recovery_return.global_height_m)."""

    def __init__(self) -> None:
        self._newest: Optional[Tuple[int, float]] = None

    def add(self, stamp_ns: int, height_above_home_m: Any, local_up_m: Any) -> None:
        if all(isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value) for value in (height_above_home_m, local_up_m)):
            self._newest = (int(stamp_ns), float(local_up_m) - float(height_above_home_m))

    def newest(self, now_ns: int) -> Optional[float]:
        """Home's height in the local frame, or None when none was heard within HOME_HEIGHT_MAX_AGE_S."""
        if self._newest is None or not 0 <= int(now_ns) - self._newest[0] <= int(HOME_HEIGHT_MAX_AGE_S * 1.0e9):
            return None
        return self._newest[1]


def attach_home_height(node: Any, specs: Any) -> Optional[HomeHeight]:
    """A HomeHeight fed by MAVROS's height above home through `node`'s own subscription, or None with the flag off.
    The executor's thin ROS side."""
    from .features import get_feature_flag

    if not any(get_feature_flag(spec.features, FLAG) for spec in specs):
        return None
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import Float64

    feed = HomeHeight()

    def on_height(message: Any) -> None:
        pose = getattr(node, "_local_pose", None)
        if pose is not None:  # (the message has no stamp of its own: it is paired with the pose of the moment it came)
            feed.add(int(node.get_clock().now().nanoseconds), message.data, pose.pose.position.z)

    node.create_subscription(Float64, HOME_HEIGHT_TOPIC, on_height, qos_profile_sensor_data)
    node.get_logger().info(f"Home height feed on ({FLAG}): {HOME_HEIGHT_TOPIC}, for the height of the recovery's global setpoints")
    return feed


def expanding_square(spacing_m: float, radius_m: float) -> Tuple[Tuple[float, float], ...]:
    """An expanding square's corners about (0, 0), east and north: legs of 1, 1, 2, 2, 3, 3... spacings, out to the
    radius. With a spacing of the picture's footprint every place within the radius is seen."""
    if not (isinstance(spacing_m, (int, float)) and isinstance(radius_m, (int, float))) or isinstance(spacing_m, bool) or not spacing_m > 0.0 or not radius_m > 0.0:
        raise ValueError(f"an expanding square needs a spacing and a radius above 0, got {spacing_m!r} and {radius_m!r}")
    points: List[Tuple[float, float]] = []
    east = north = 0.0
    directions = ((1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0))
    leg, turn = 1, 0
    while True:
        for _ in range(2):
            de, dn = directions[turn % 4]
            east, north = east + de * leg * spacing_m, north + dn * leg * spacing_m
            points.append((east, north))
            turn += 1
        if leg * spacing_m / 2.0 >= radius_m:
            return tuple(points)
        leg += 1


def plan_from_config(config: Any, features: Any, get_flag: Any, search_waypoints: Sequence[Tuple[float, float]] = (), footprint_per_metre: Optional[float] = None) -> Plan:
    """The plan from a mission's `config` block and the sequence's flags. Raises ValueError for what cannot be flown."""
    config = dict(config or {})
    for flag, why in UNBUILT_FLAGS.items():
        if get_flag(features, flag):
            raise ValueError(f"the flag {flag} is on, and {why}")
    known = {
        "hook_below_m", "suspension_length_m", "vehicle_kg", "load_kg", "capture_half_width_m", "hook_forward_left_m", "handle_up_m", "transit_height_m",
        "search_height_m", "search_speed_mps", "approach_height_m", "centre_above_handle_m", "carry_height_m", "carry_speed_mps", "pendulum_m", "clear_aside_m",
        "time_budget_s", "max_attempts", "land_after",
    }  # fmt: skip
    unknown = sorted(set(config) - known - {"return_target", "engage"})
    if unknown:
        raise ValueError(f"the recovery mission has no setting(s) {', '.join(unknown)}")
    values = {key: config[key] for key in known if key in config}
    if "hook_forward_left_m" in values:
        offset = values["hook_forward_left_m"]
        if not isinstance(offset, (list, tuple)) or len(offset) != 2 or not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in offset):
            raise ValueError(f"hook_forward_left_m must be [forward, left] in metres, got {offset!r}")
        values["hook_forward_left_m"] = (float(offset[0]), float(offset[1]))
    for needed in ("hook_below_m", "suspension_length_m", "vehicle_kg", "load_kg"):
        if needed not in values:
            raise ValueError(f"{needed} is not given: the mechanism's and the aircraft's numbers have no defaults")
    engage = config.get("engage") or {}
    if not isinstance(engage, dict):
        raise ValueError(f"engage must be a block of the engage's settings, got {engage!r}")
    extra = dict(search_waypoints=tuple(search_waypoints), swing_shaping=bool(get_flag(features, SWING_FLAG)), gps_untrusted=bool(get_flag(features, UNTRUSTED_FLAG)),
                 homing=any(bool(get_flag(features, flag)) for flag in HOMING_FLAGS), position_step_guard=bool(get_flag(features, STEP_FLAG)))  # fmt: skip
    if footprint_per_metre is not None:
        extra["footprint_per_metre"] = footprint_per_metre
    return_target = back.parse_return_target(config.get("return_target"))
    # Each kind of homing knows one place: the keyframes the takeoff point, the marker the place it lies at. Neither is taken for a published point.
    if get_flag(features, "keyframe_homing") and return_target.kind != back.TAKEOFF:
        raise ValueError(f"the flag keyframe_homing is on and the return target is {return_target.kind}: the takeoff climb's keyframes know only the takeoff point")
    if get_flag(features, "marker_homing") and return_target.kind not in (back.TAKEOFF, back.MARKER):
        raise ValueError(f"the flag marker_homing is on and the return target is {return_target.kind}: a home marker lies at the takeoff point or is the return target itself ({{marker: id, near: [lat, lon]}})")
    try:
        return Plan(**values, **extra, return_target=return_target, engage=grip.EngagePlan(**engage))
    except TypeError as error:
        raise ValueError(f"the engage's settings are not ones it has ({error})") from error


__all__ = ["Plan", "Readings", "FrameStep", "Target", "Command", "RecoveryFlight", "HomeHeight", "attach_home_height", "expanding_square", "plan_from_config", "FLAG", "UNTRUSTED_FLAG", "SWING_FLAG", "STEP_FLAG", "UNBUILT_FLAGS"]
