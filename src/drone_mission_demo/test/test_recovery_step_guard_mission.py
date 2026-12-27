"""The recovery mission with the position step guard (flag position_step_guard), through its real update().

The world is drone_mission_core's test_recovery_step_guard.SteppedWorld: a local frame that steps under the mission,
followed by the real follower. The context is test_package_recovery_mission's, reading that world as the executor
would give it: the pose and the fix in the frame as it stands, and `position_step()` with the follower's word.
"""

import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_package_recovery_mission as mission_tests  # noqa: E402  (installs the ROS stand-ins, and has the context)

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "src" / "drone_mission_core" / "test"))
import test_recovery_step_guard as step_tests  # noqa: E402

from drone_mission_core import position_step, recovery_flight, target_access  # noqa: E402
from drone_mission_core.features import FLAG_REQUIRES  # noqa: E402
from drone_mission_core.mission_api import MissionStatus  # noqa: E402
from drone_mission_demo.missions import package_recovery_mission as mission_module  # noqa: E402

GUARD = {**mission_tests.ON, "position_step_guard": True}


class SteppedContext(mission_tests.Context):
    """The executor as the mission sees it, over a world whose local frame can step."""

    guard_on = True

    def __init__(self, world):
        super().__init__(world)
        self.lean_sets, self.asked = [], 0
        self.reported = None

    def begin_tick(self):
        self.world.readings()  # the world's own tick: the frame as it stands now, and the follower's word on it
        self.world.seen.pop()
        self.reported = self.world.reported

    @property
    def local_pose(self):
        pose = super().local_pose
        pose.pose.position.x, pose.pose.position.y = self.reported.e, self.reported.n
        return pose

    @property
    def global_gps(self):
        lat, lon = self.reported.fix
        return SimpleNamespace(latitude=lat, longitude=lon, status=SimpleNamespace(status=0), header=SimpleNamespace(stamp=self._stamp(0.1)))

    def latlon_to_local_enu(self, latitude, longitude):
        # The fix and the pose of its moment have both moved with the frame, so a latitude and longitude comes out
        # where it was before any step (mission_context.latlon_to_local_enu pairs the two).
        return self.world.anchor.to_local(latitude, longitude)

    def primary_target(self, class_id, near=None):
        self.near_asked.append((class_id, near))
        target = self.reported.target
        if class_id != "bucket" or target is None:
            return None
        return target_access.PrimaryTarget("bucket", 7, "CONFIRMED", (target.e, target.n, 0.2), ((0.01, 0.0), (0.0, 0.01)), target.sigma_m, target.age_s, 0)

    def position_step(self):
        self.asked += 1
        return self.world.state if self.guard_on else None

    def vehicle_velocity(self):
        return (0.0, 0.0, 0.0)  # (the test world's vehicle is where it is told at once: still whenever it holds)

    def set_local_velocity_setpoint(self, east_mps, north_mps, up_mps=0.0, yaw_deg=90.0):
        assert (east_mps, north_mps, up_mps) == (0.0, 0.0, 0.0)
        self.stands = getattr(self, "stands", []) + [round(self.world.t, 2)]
        self.command = recovery_flight.Command()

    def set_attitude_lean_setpoint(self, east_mps2, north_mps2, yaw_deg=90.0):
        assert (round(east_mps2, 6), round(north_mps2, 6)) == (0.0, 0.0)  # level before the step, and still: the hold's lean is level
        self.lean_sets.append(round(self.world.t, 2))
        self.command = recovery_flight.Command(frame=recovery_flight.LOCAL, lean=(east_mps2, north_mps2))

    def tick(self, mission_):
        self.begin_tick()
        return super().tick(mission_)


def fly(features=GUARD, context_class=SteppedContext, step_in=None, before=None, **world):
    config = world.pop("config", {})
    world = step_tests.SteppedWorld(step_in=step_in, **world)
    context = context_class(world)
    if before is not None:
        before(world)
    mission_ = mission_tests.mission(features=features, **config)
    mission_.on_enter(context)
    world.flight = mission_.flight
    status = MissionStatus.RUNNING
    for _ in range(900 * 20):
        status = context.tick(mission_)
        if status != MissionStatus.RUNNING:
            break
    mission_.on_exit(context)
    return mission_, context, world, status


def said(context, text):
    return [line for line in context.infos + context.errors if text in line]


@pytest.mark.parametrize("shape", [step_tests.stays, step_tests.slides])
@pytest.mark.parametrize("state", [recovery_flight.TRANSIT, recovery_flight.CONE_DESCENT, recovery_flight.VERIFY_ATTACH, recovery_flight.RETURN, recovery_flight.SET_DOWN])
def test_with_the_flag_on_a_step_is_held_through_and_the_bucket_comes_down_at_the_true_takeoff(state, shape):
    mission_, context, world, status = fly(step_in=state, shape=shape)
    assert status == MissionStatus.SUCCESS and world.stepped_s is not None
    assert math.hypot(*world.bucket) < 0.4 and not world.attached  # over the ground: at the takeoff point
    assert world.moved_after_the_step(1.5) <= 0.3
    assert context.asked >= len(world.path) - 2 * len(context.gripper_calls)  # the guard is asked every tick (the world's path has two entries on a tick with a gripper command)
    # The hold's setpoints went out through the context: an attitude while the frame moved fast and 0.3 s more, the point after.
    assert context.lean_sets and context.lean_sets[0] == pytest.approx(world.stepped_s, abs=0.01)
    assert context.lean_sets[-1] - world.stepped_s <= (0.45 if shape is step_tests.stays else 1.6)
    # From the step on nothing is commanded in the global frame, and a failure's abort is a landing.
    after = [command for command, point in zip(world.commands, world.path) if point[0] >= world.stepped_s]
    assert all(command.frame != recovery_flight.GLOBAL for command in after)
    assert context.named == "LAND" and mission_.flight.stepped
    # And the log says what happened, once each.
    (began,) = said(context, "position step: the local position stepped")
    (followed,) = said(context, "position step followed")
    assert "north +10.00" in followed if shape is step_tests.stays else "north -0.37" in followed


def test_with_the_flag_on_and_no_step_the_mission_flies_what_it_flies_without_it():
    def flown(features, context_class):
        _mission, context, world, status = fly(features=features, context_class=context_class)
        assert status == MissionStatus.SUCCESS
        return context.local_sets, context.global_sets, [release for _t, release in context.gripper_calls], context.modes, context.abort_modes, len(world.path)

    class NeverAsked(SteppedContext):
        def position_step(self):
            raise AssertionError("the guard is not asked with the flag off")

    off = flown(mission_tests.ON, NeverAsked)
    assert flown(GUARD, SteppedContext) == off
    assert flown({**mission_tests.ON, "position_step_guard": False}, NeverAsked) == off
    assert len(off[0]) > 1000 and len(off[1]) > 20


def test_with_the_flag_off_a_step_is_not_looked_at_and_nothing_of_the_guards_is_commanded():
    class NeverAsked(SteppedContext):
        def position_step(self):
            raise AssertionError("the guard is not asked with the flag off")

        def set_attitude_lean_setpoint(self, *args, **kwargs):
            raise AssertionError("no attitude setpoint with the flag off")

    mission_, context, world, status = fly(features=mission_tests.ON, context_class=NeverAsked, step_in=recovery_flight.VERIFY_ATTACH)
    assert world.moved_after_the_step() > 5.0  # the vehicle went with the step: what the flag is for
    assert not mission_.flight.stepped and not said(context, "position step")


@pytest.mark.parametrize("state, ends", [(recovery_flight.TRANSIT, "no position from the flight controller"), (recovery_flight.RETURN, "landed with the bucket on the hook")])
def test_a_step_that_cannot_be_followed_is_no_position_and_said_once(state, ends):
    mission_, context, world, status = fly(step_in=state, velocity=False)
    assert status == MissionStatus.FAILURE and world.state.lost
    assert any(ends in line for line in context.errors) and context.named == "LAND"
    (lost,) = said(context, "position step: the local position can no longer be followed")
    assert "velocity" in lost and "no position" in lost
    assert not context.lean_sets
    after = [command for command, point in zip(world.commands, world.path) if point[0] >= world.stepped_s]
    assert all(command.frame is None for command in after)  # nothing new is commanded into a frame that is not known


def test_when_the_frame_is_given_up_in_the_middle_of_a_lean_one_zero_velocity_replaces_the_attitude():
    class VelocityGoes(step_tests.SteppedWorld):
        def readings(self):
            if self.stepped_s is not None and self.t - self.stepped_s >= 0.4:
                self.velocity = False
            return super().readings()

    world = VelocityGoes(step_in=recovery_flight.CENTRE, shape=step_tests.slides)
    context = SteppedContext(world)
    mission_ = mission_tests.mission(features=GUARD)
    mission_.on_enter(context)
    world.flight = mission_.flight
    status = MissionStatus.RUNNING
    while status == MissionStatus.RUNNING:
        status = context.tick(mission_)
    assert status == MissionStatus.FAILURE and world.state.lost
    assert context.lean_sets and len(context.stands) == 1 and context.stands[0] == pytest.approx(context.lean_sets[-1] + 0.05, abs=0.01)


def test_the_executor_without_a_guard_is_flown_as_with_the_flag_off():
    """(It cannot happen: the executor attaches the guard whenever the flag is on. If it did, nothing is assumed.)"""

    class NoGuard(SteppedContext):
        guard_on = False

    mission_, context, world, status = fly(context_class=NoGuard)
    assert status == MissionStatus.SUCCESS and not context.lean_sets and math.hypot(*world.bucket) < 0.4


def test_a_pickup_and_a_boundary_placed_after_a_step_are_placed_in_the_frame_as_it_has_moved():
    def a_step_before_the_mission(world):
        for tick in range(60):
            if tick == 10:
                world.step_now()
            world.readings()
            world.apply(recovery_flight.Command())

    square = [list(step_tests.flight_tests.World().anchor.to_global(east, north)) for east, north in ((-20.0, -20.0), (70.0, -20.0), (70.0, 70.0), (-20.0, 70.0))]
    mission_, context, world, status = fly(before=a_step_before_the_mission, config={"flight_boundary": square})
    assert world.state.steps == 1 and world.state.shift == pytest.approx((0.0, 10.0), abs=0.01)
    assert status == MissionStatus.SUCCESS and recovery_flight.SEARCH not in mission_.flight.transitions  # the bucket was where the pickup was placed
    assert mission_._placed == pytest.approx((40.0, 40.0), abs=0.01) and mission_._boundary[0] == pytest.approx((-20.0, -10.0), abs=0.01)
    assert mission_.flight.stepped and not context.global_sets and context.named == "LAND"
    # A step once they are placed moves them again.
    mission_, context, world, status = fly(step_in=recovery_flight.TRANSIT, config={"flight_boundary": square})
    assert status == MissionStatus.SUCCESS and mission_._placed == pytest.approx((40.0, 40.0), abs=0.01) and mission_._boundary[2] == pytest.approx((70.0, 80.0), abs=0.01)


def test_the_flag_is_the_recovery_missions_and_ships_off():
    assert mission_module.STEP_FLAG == position_step.FLAG == recovery_flight.STEP_FLAG == "position_step_guard"
    assert FLAG_REQUIRES[position_step.FLAG] == ("package_recovery",)
    assert mission_tests.LOADED["features"]["position_step_guard"] is False
    assert mission_tests.mission(features=GUARD).plan.position_step_guard is True and mission_tests.mission().plan.position_step_guard is False
