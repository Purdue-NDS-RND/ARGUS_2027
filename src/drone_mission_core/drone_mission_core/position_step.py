"""The position step guard: the local frame's own steps, told from the vehicle's movement. No ROS in the logic.

Behind the mission flag `position_step_guard`, which defaults to false and
needs `package_recovery`. With the flag off the executor makes none of this.

When the flight controller's estimator takes a position it had been
rejecting (a GPS glitch outlasting EKF3's timeout, a lane switch to a core
that took the glitched fix), the local position MAVROS reports steps while
the vehicle stands still. ArduPilot reports no reset that MAVROS passes on,
so the step itself is the report: a move between two consecutive poses that
the reported velocity does not explain. The velocity stays honest through
such a step (within 0.03 m/s of the simulator's in the flight logs of 26
December 2026), which is what makes the position's move, less the velocity's
share of it, the frame's.

EKF3's steps come in more than one shape (docs/results/2026-12-27-position-step-guard.md):
a whole step in one sample, or a step in one sample and then a slide back
over most of a second, in which no pair of poses at 30 Hz is 0.5 m apart. So
a step *begins* with a pair START_M or more apart, and from then on every
pair is followed, however small, until the frame has kept to one place
for SETTLE_WINDOW_S. Outside a step nothing is followed: position and velocity
disagree by a few centimetres a second in every flight (0.4 to 0.75 m over
ten seconds in those logs), and following that for a whole flight would move
the mission's points by noise. A position that drifts slowly is therefore
not a step, and is not followed.

`StepFollower` is the rule. `PositionStepGuard` is what the executor holds:
it gives the follower each pose with the velocity of its pair from the pose
history, and tells its listeners (the target estimator's tracks) each shift
as it is followed, so that the tracks and the mission move by one and the
same shift. `attach_position_step` is the thin ROS side: one subscription.

Nothing is followed before the vehicle is armed: on the ground the estimator
may still be finding its place, and a step then is a correction.

A step that cannot be followed is said, once and for good (`StepState.lost`):
no velocity to hold it against, a gap in the poses across it, a net shift
over MAX_NET_SHIFT_M, a frame still stepping about FOLLOW_LIMIT_S after it began,
or a listener that failed (its tracks are then no longer where the mission's
points are). The mission treats that as no position.

The standard library only.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Any, Callable, Deque, Iterable, List, Optional, Sequence, Tuple

FLAG = "position_step_guard"

START_M = 0.5  # a pair of poses this far apart, beyond what the velocity explains, begins a step (estimator_feed's RESET_MIN_STEP_M)
MAX_PAIR_GAP_S = 0.12  # two poses further apart than this are a gap in the poses (as the pose history's)
# The frame has come to rest when, over SETTLE_WINDOW_S, it has kept within SETTLE_M of one place. Sized on the logs: a
# hover's position and velocity disagree by 0.03 m in a second (median; 0.07 m at the 99th percentile), and EKF3, after a
# slide, creeps back to the truth at about 0.11 m/s for two seconds, which this follows, and then at 0.03 m/s, which
# nothing can tell from the hover's own disagreement.
SETTLE_WINDOW_S = 1.0
SETTLE_M = 0.07
HOLD_AFTER_S = 1.0  # the mission holds while a step is followed and for this long after
MAX_NET_SHIFT_M = 25.0  # a frame further than this from where it began is not followed
FOLLOW_LIMIT_S = 6.0  # a frame not at rest this long after its step began is followed no further (the slides in the logs are at rest within 5 s)
GAP_ACCEL_MPS2 = 4.0  # across a gap in the poses, what the vehicle may have done that the velocities at its ends do not show
NO_VELOCITY_SPEED_MPS = 10.0  # with no velocity at all, a pair is a step when it is START_M further apart than this speed would take the vehicle
CLOCK_STEP_SAMPLES = 3  # this many poses in a row from well before the newest: the clock stepped back (as the pose history's)
STAMP_AHEAD_S = 1.0  # a pose's stamp may be this far ahead of the clock the hold is asked with and still count as just now

Pair = Tuple[float, float]


@dataclass(frozen=True)
class StepState:
    """What the follower says of the local frame at one moment."""

    shift: Pair = (0.0, 0.0)  # east and north the frame has moved, in all, since the follower began
    following: bool = False  # a step has begun and the frame has not yet come to rest
    hold: bool = False  # following, or within HOLD_AFTER_S of the frame coming to rest
    steps: int = 0  # steps begun
    lost: str = ""  # why the frame can no longer be followed; empty while it can


@dataclass(frozen=True)
class StepRecord:
    """One step, for the log."""

    began_ns: int
    settled_ns: Optional[int]  # None while it is being followed
    shift: Pair  # what this step moved the frame by, so far
    largest_m: float  # the furthest the frame stood from where the step began


class StepFollower:
    """Poses and the velocity of each pair in; the frame's shift out."""

    def __init__(self) -> None:
        self._previous: Optional[Tuple[int, Pair]] = None
        self._behind = 0
        self._total: Pair = (0.0, 0.0)
        self._following = False
        self._began_ns = 0
        self._began_total: Pair = (0.0, 0.0)
        self._largest_m = 0.0
        self._settled_ns: Optional[int] = None
        self._window: Deque[Tuple[int, float, float]] = deque()
        self._steps = 0
        self._lost = ""
        self.last_step: Optional[StepRecord] = None

    @property
    def last_stamp_ns(self) -> Optional[int]:
        """The stamp of the pose last taken, or None before the first."""
        return None if self._previous is None else self._previous[0]

    def stand_by(self) -> None:
        """Not flying: nothing is followed or held for, and the next pose is not paired with one from before.

        A step being followed when the vehicle disarms (in the last moments of a landing) is followed no further: on
        the ground there is nothing to hold, and a mission held there would never see that it has landed.
        """
        self._previous = None
        if self._following:
            self._following, self._settled_ns = False, None

    def lose(self, why: str) -> None:
        """The frame can no longer be followed. The first reason stands, and so does the shift followed until then."""
        if not self._lost:
            self._lost = str(why)
            self._following = False

    def state(self, now_ns: int) -> StepState:
        hold = False
        if not self._lost:
            # (the pose that settled it may be stamped a little ahead of the clock asked with: that is still within the second)
            hold = self._following or (self._settled_ns is not None and -int(STAMP_AHEAD_S * 1.0e9) <= int(now_ns) - self._settled_ns < int(HOLD_AFTER_S * 1.0e9))
        return StepState(self._total, self._following, hold, self._steps, self._lost)

    def add(self, stamp_ns: int, position: Sequence[float], velocity: Optional[Sequence[float]]) -> Optional[Pair]:
        """The next pose, and the velocity reported over the pair it makes with the one before (None when there is none).

        Returns what the frame moved by in this pair (east, north) when that is followed, None otherwise.
        """
        stamp_ns = int(stamp_ns)
        here = (float(position[0]), float(position[1]))
        if not all(math.isfinite(value) for value in here):
            return None
        previous = self._previous
        if previous is not None and stamp_ns <= previous[0]:
            if stamp_ns >= previous[0] - int(MAX_PAIR_GAP_S * 1.0e9):
                return None  # the same pose again, or one a little out of order
            self._behind += 1
            if self._behind < CLOCK_STEP_SAMPLES:
                return None
            # The clock has stepped back: the pairs start again from here. The shift followed so far stands.
            if self._following:
                self.lose("the clock stepped back while a position step was being followed")
            self._behind, self._previous = 0, (stamp_ns, here)
            return None
        self._behind, self._previous = 0, (stamp_ns, here)
        if previous is None or self._lost:
            return None
        gap_s = (stamp_ns - previous[0]) * 1.0e-9
        moved = (here[0] - previous[1][0], here[1] - previous[1][1])
        known = velocity is not None and all(isinstance(value, (int, float)) and math.isfinite(value) for value in (velocity[0], velocity[1]))
        if known:
            unexplained = (moved[0] - float(velocity[0]) * gap_s, moved[1] - float(velocity[1]) * gap_s)
        if gap_s > MAX_PAIR_GAP_S:
            if self._following:
                self.lose(f"a gap of {gap_s:.2f} s in the poses while a position step was being followed")
            elif known and math.hypot(*unexplained) >= START_M + 0.5 * GAP_ACCEL_MPS2 * gap_s * gap_s:
                self.lose(f"the position stepped {math.hypot(*unexplained):.1f} m across a gap of {gap_s:.2f} s in the poses")
            elif not known and math.hypot(*moved) >= START_M + NO_VELOCITY_SPEED_MPS * gap_s:
                self.lose(f"the position stepped {math.hypot(*moved):.1f} m across a gap of {gap_s:.2f} s in the poses, with no velocity")
            return None
        if not known:
            if self._following:
                self.lose("no velocity while a position step was being followed")
            elif math.hypot(*moved) >= START_M + NO_VELOCITY_SPEED_MPS * gap_s:
                self.lose(f"the position stepped {math.hypot(*moved):.1f} m with no velocity to hold it against")
            return None
        if not self._following:
            if math.hypot(*unexplained) < START_M:
                return None
            self._following, self._began_ns, self._began_total, self._largest_m = True, stamp_ns, self._total, 0.0
            self._settled_ns = None
            self._window.clear()
            self._steps += 1
        self._total = (self._total[0] + unexplained[0], self._total[1] + unexplained[1])
        own = (self._total[0] - self._began_total[0], self._total[1] - self._began_total[1])
        self._largest_m = max(self._largest_m, math.hypot(*own))
        self._window.append((stamp_ns, unexplained[0], unexplained[1]))
        window_ns = int(SETTLE_WINDOW_S * 1.0e9)
        while self._window and self._window[0][0] <= stamp_ns - window_ns:
            self._window.popleft()
        if math.hypot(*self._total) > MAX_NET_SHIFT_M:
            self.lose(f"the position has stepped {math.hypot(*self._total):.1f} m in all, over the {MAX_NET_SHIFT_M:g} m that is followed")
        elif stamp_ns - self._began_ns >= window_ns and self._at_rest():
            self._following, self._settled_ns = False, stamp_ns
        elif stamp_ns - self._began_ns >= int(FOLLOW_LIMIT_S * 1.0e9):
            # Not at rest after this long. Under START_M over the window it is no longer a step (a slow drift, or the
            # velocity a little off, neither of which is followed): the following ends here. More, and it is not followed.
            if math.hypot(sum(entry[1] for entry in self._window), sum(entry[2] for entry in self._window)) < START_M:
                self._following, self._settled_ns = False, stamp_ns
            else:
                self.lose(f"the position was still moving against the velocity {FOLLOW_LIMIT_S:g} s after it stepped")
        self.last_step = StepRecord(self._began_ns, self._settled_ns, own, self._largest_m)
        return unexplained

    def _at_rest(self) -> bool:
        """Whether the frame has kept within SETTLE_M of one place over the window: its path through the window, pair
        by pair, fits in a box that small. (The window's sum alone would call a slide at rest as it turns round.)"""
        east = north = 0.0
        low_east = high_east = low_north = high_north = 0.0
        for _stamp_ns, d_east, d_north in self._window:
            east, north = east + d_east, north + d_north
            low_east, high_east = min(low_east, east), max(high_east, east)
            low_north, high_north = min(low_north, north), max(high_north, north)
        return math.hypot(high_east - low_east, high_north - low_north) < SETTLE_M


G_MPS2 = 9.80665


def lean_of(orientation: Sequence[float]) -> Optional[Pair]:
    """The horizontal acceleration (east, north, m/s/s) a vehicle's attitude gives it: g times its lean, in the direction
    it leans. `orientation` is x, y, z, w as MAVROS's pose has it (body forward-left-up in east-north-up). None for an
    attitude that is no hover's (over 60 degrees) or not a rotation."""
    try:
        x, y, z, w = (float(value) for value in orientation)
    except (TypeError, ValueError):
        return None
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if not math.isfinite(norm) or norm < 1.0e-6:
        return None
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    up = (2.0 * (x * z + w * y), 2.0 * (y * z - w * x), 1.0 - 2.0 * (x * x + y * y))  # the body's up axis in east-north-up
    if up[2] < 0.5:
        return None
    return (G_MPS2 * up[0] / up[2], G_MPS2 * up[1] / up[2])


def lean_quaternion(east_mps2: float, north_mps2: float, yaw_rad: float) -> Tuple[float, float, float, float]:
    """The attitude (x, y, z, w, as `lean_of` reads one) that leans for a horizontal acceleration, heading `yaw_rad`
    (from east, anticlockwise)."""
    size = math.sqrt(east_mps2 * east_mps2 + north_mps2 * north_mps2 + G_MPS2 * G_MPS2)
    up = (east_mps2 / size, north_mps2 / size, G_MPS2 / size)
    ahead = (math.cos(yaw_rad), math.sin(yaw_rad), 0.0)
    left = (up[1] * ahead[2] - up[2] * ahead[1], up[2] * ahead[0] - up[0] * ahead[2], up[0] * ahead[1] - up[1] * ahead[0])
    length = math.sqrt(sum(value * value for value in left))
    left = tuple(value / length for value in left)
    forward = (left[1] * up[2] - left[2] * up[1], left[2] * up[0] - left[0] * up[2], left[0] * up[1] - left[1] * up[0])
    m00, m10, m20 = forward
    m01, m11, m21 = left
    m02, m12, m22 = up
    # (the lean is under 90 degrees and the heading is the body's own, so w is the largest term but for a heading near due west)
    trace = m00 + m11 + m22
    if trace > 0.0:
        s = 2.0 * math.sqrt(trace + 1.0)
        return ((m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25 * s)
    s = 2.0 * math.sqrt(1.0 + m22 - m00 - m11)
    return ((m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m10 - m01) / s)


Listener = Callable[[int, int, Pair], None]


class PositionStepGuard:
    """The follower as the executor holds it: fed from the pose history, heard by whatever keeps places in the local frame."""

    def __init__(self, velocity_at: Callable[[int], Optional[Sequence[float]]], flying: Optional[Callable[[], bool]] = None) -> None:
        self.follower = StepFollower()
        self._velocity_at = velocity_at
        # Whether the vehicle is armed, when the executor can say: before it is, the estimator may still be finding its
        # place (an origin set, a first fix taken), and a step then is a correction, not something to hold against.
        self._flying = flying
        self._listeners: List[Listener] = []

    def listen(self, listener: Listener) -> None:
        """`listener(pose before, pose after, (east, north))` for every shift followed, as it is followed."""
        self._listeners.append(listener)

    def on_pose(self, stamp_ns: int, position: Sequence[float]) -> None:
        """Every pose from the flight controller. A pose already given (the same stamp) is not counted twice."""
        stamp_ns = int(stamp_ns)
        if self._flying is not None and not self._flying():
            self.follower.stand_by()
            return
        before_ns = self.follower.last_stamp_ns
        velocity = None
        if before_ns is not None and stamp_ns > before_ns:
            ends = [found for found in (self._velocity_at(before_ns), self._velocity_at(stamp_ns)) if found is not None]
            if ends:
                velocity = (sum(end[0] for end in ends) / len(ends), sum(end[1] for end in ends) / len(ends))
        step = self.follower.add(stamp_ns, position, velocity)
        if step is None or step == (0.0, 0.0):
            return
        for listener in self._listeners:
            try:
                listener(before_ns, stamp_ns, step)
            except Exception as error:  # noqa: BLE001  (what the listener keeps is no longer where the mission's points are)
                self.follower.lose(f"a listener to the position step failed ({type(error).__name__}: {error})")

    def state(self, now_ns: int) -> StepState:
        return self.follower.state(int(now_ns))


def _stamp_ns(stamp: Any) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def attach_position_step(node: Any, specs: Iterable[Any], pose_buffer: Any) -> Optional[PositionStepGuard]:
    """A PositionStepGuard fed by `node`'s own subscription to the pose, or None when the flag is off."""
    from .features import get_feature_flag

    if not any(get_feature_flag(spec.features, FLAG) for spec in specs):
        return None
    if pose_buffer is None:
        raise ValueError(f"{FLAG} needs the pose history for the velocity: turn use_frame_time_pose on with it")
    from geometry_msgs.msg import PoseStamped
    from rclpy.qos import qos_profile_sensor_data

    from .frame_time import POSE_TOPIC

    def armed() -> bool:
        return bool(getattr(getattr(node, "_mavros_state", None), "armed", False))

    guard = PositionStepGuard(pose_buffer.velocity_at, armed)
    logger = node.get_logger()

    def on_pose(message: Any) -> None:
        try:
            position = message.pose.position
            guard.on_pose(_stamp_ns(message.header.stamp), (position.x, position.y))
        except Exception as error:  # noqa: BLE001  (inside the executor: the tick goes on, and the mission is told the frame is not followed)
            guard.follower.lose(f"the position step guard failed on a pose ({type(error).__name__}: {error})")
            logger.error(f"Position step guard: {guard.follower.state(0).lost}", throttle_duration_sec=5.0)

    # After the pose history's own subscription, so the history already holds the pose this callback is given.
    node.create_subscription(PoseStamped, POSE_TOPIC, on_pose, qos_profile_sensor_data)
    logger.info(f"Position step guard on ({FLAG}): while armed, a step of {START_M:g} m or more in {POSE_TOPIC} that the velocity does not explain is followed")
    return guard


__all__ = ["FLAG", "StepState", "StepRecord", "StepFollower", "PositionStepGuard", "attach_position_step", "lean_of", "lean_quaternion"]
