"""Timer-driven mission executor node."""

from __future__ import annotations

from typing import Optional

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from mavros_msgs.msg import (
    AttitudeTarget,
    ExtendedState,
    GlobalPositionTarget,
    PositionTarget,
    State,
)
from mavros_msgs.srv import CommandLong, CommandTOL, SetMode
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
from std_srvs.srv import SetBool

from .features import apply_feature_overrides
from .mission_api import MissionFailurePolicy, MissionStatus
from .mission_context import MissionContext
from .registry import IMPORT_FAILURES, create_mission, import_mission_modules, load_sequence_file

# The fallback: this file is June 2026's, and with every flag off it imports no 2027 module, so that one which
# cannot be imported on the aircraft cannot stop a 2026 flight. With any flag on in the sequence, every 2027
# module the executor uses is imported while it starts (_load_sequence and _attach_2027): on the ground, so a
# module that cannot be imported then stops the executor before take-off, never in the air.


def any_flag_on(specs) -> bool:
    """Whether any mission of the sequence has any feature flag on, read as get_feature_flag reads one."""
    return any(bool(value) for spec in specs for value in (spec.features or {}).values())


class MissionExecutorNode(Node):
    """Executes a mission sequence one mission at a time."""

    def __init__(self) -> None:
        super().__init__("mission_executor")

        self.declare_parameter("sequence_file", "")
        self.declare_parameter("mission_modules", Parameter.Type.STRING_ARRAY)
        self.declare_parameter("loop_rate_hz", 20.0)
        self.declare_parameter("abort_rtl_mode", "RTL")
        # Flags to turn on for this launch without editing config YAML, as
        # "a,b" or "a=true,b=false". Empty (the default) changes nothing.
        self.declare_parameter("feature_overrides", "")

        self._mavros_state: Optional[State] = None
        self._local_pose: Optional[PoseStamped] = None
        self._extended_state: Optional[ExtendedState] = None
        self._global_gps: Optional[NavSatFix] = None
        self._target_detection: Optional[PointStamped] = None
        self._image_size: Optional[tuple[int, int]] = None
        self._managed_global_setpoint: Optional[GlobalPositionTarget] = None
        self._managed_local_velocity_setpoint: Optional[PositionTarget] = None
        self._managed_attitude_setpoint: Optional[AttitudeTarget] = None

        self._local_setpoint_pub = self.create_publisher(
            PoseStamped,
            "/mavros/setpoint_position/local",
            10,
        )
        self._global_setpoint_pub = self.create_publisher(
            GlobalPositionTarget,
            "/mavros/setpoint_raw/global",
            10,
        )
        self._local_velocity_setpoint_pub = self.create_publisher(
            PositionTarget,
            "/mavros/setpoint_raw/local",
            10,
        )
        self._attitude_setpoint_pub = self.create_publisher(
            AttitudeTarget,
            "/mavros/setpoint_raw/attitude",
            10,
        )

        self.create_subscription(State, "/mavros/state", self._on_mavros_state, 10)
        self.create_subscription(
            PoseStamped,
            "/mavros/local_position/pose",
            self._on_local_pose,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            ExtendedState,
            "/mavros/extended_state",
            self._on_extended_state,
            10,
        )
        self.create_subscription(
            NavSatFix,
            "/mavros/global_position/global",
            self._on_global_gps,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            PointStamped,
            "/drone_package_drop/target_detection",
            self._on_target_detection,
            10,
        )
        self.create_subscription(
            PointStamped,
            "/drone_package_drop/image_size",
            self._on_image_size,
            10,
        )

        self._takeoff_client = self.create_client(CommandTOL, "drone_utils/takeoff")
        self._mode_client = self.create_client(SetMode, "/mavros/set_mode")
        self._command_client = self.create_client(CommandLong, "/mavros/cmd/command")
        self._target_cv_control_client = self.create_client(
            SetBool,
            "/drone_package_drop/set_target_cv_enabled",
        )

        self._mission_context = MissionContext(self)
        self._sequence = self._load_sequence()
        # What the 2027 flags attach to the executor: all None with every flag off, as in 2026.
        self._pose_buffer = None
        self._ground_height = None
        self._height_estimator = None
        self._throttle = None
        self._home_height = None
        self._mission_upload = None
        self._localisation_control_client = None
        self._marker_tracks = None
        self._gps_health = None
        self._position_step = None
        self._target_estimator = None
        self._precision_loiter = None
        self._time_health = None
        self._takeover = None
        self._takeover_tick = None
        self._actuation_lock = None
        if any_flag_on([mission.spec for mission in self._sequence]):
            self._attach_2027()
        self._active_index = 0
        self._active_mission = None
        self._abort_requested = False
        self._abort_mode_future = None
        self._abort_mode_requested = False
        # None, as in 2026: the abort asks for the abort_rtl_mode parameter. A mission may name another mode
        # for as long as it holds (MissionContext.set_abort_mode; the recovery mission, with the bucket on its hook).
        self._abort_mode_override = None
        self._done_logged = False

        rate = self.get_parameter("loop_rate_hz").get_parameter_value().double_value
        self._timer = self.create_timer(1.0 / max(rate, 1.0), self._control_loop)

        self.get_logger().info(
            f"Mission executor initialized with {len(self._sequence)} mission(s)"
        )

    def _attach_2027(self) -> None:
        """Only with a flag on in the sequence: import the 2027 modules and attach what each flag asks for.

        Each `attach_` answers None unless its own flag is on, as it did when all of them were called at every start.
        """
        from . import gps_health, target_access  # noqa: F401  (target_access is mission_context.py's: loaded here, on the ground)
        from .actuation_lock import attach_actuation_lock
        from .estimator_feed import attach_target_estimator
        from .frame_time import attach_ground_height, attach_pose_buffer
        from .gps_health import attach_gps_health
        from .gps_route import attach_mission_upload
        from .position_step import attach_position_step
        from .height_estimator import attach_height_estimator
        from .precision_loiter import attach_precision_loiter
        from .recovery_flight import attach_home_height
        from .revisit import attach_tracks
        from .set_down import attach_throttle
        from .survey_search import attach_localisation_control
        from .takeover import attach_takeover, takeover_tick
        from .time_guard import attach_time_health

        # None unless a mission has the use_frame_time_pose flag on: then the
        # last five seconds of pose and velocity, fed by its own subscriptions.
        self._pose_buffer = attach_pose_buffer(
            self, [mission.spec for mission in self._sequence]
        )
        # None without the pose buffer: with it, where the ground is by the
        # rangefinder, for projection v2 (FND-05).
        self._ground_height = attach_ground_height(self, self._pose_buffer)
        # None unless a mission has the use_height_estimator flag on: then the
        # height estimator (CEN-03), fed by its own rangefinder subscription.
        self._height_estimator = attach_height_estimator(
            self, [mission.spec for mission in self._sequence], self._pose_buffer
        )
        # None unless a mission has the delivery_soft_set_down flag on: then
        # the flight controller's throttle, for the set-down's contact rule (CEN-05).
        self._throttle = attach_throttle(
            self, [mission.spec for mission in self._sequence]
        )
        # None unless a mission has the package_recovery flag on: then home's
        # height in the local frame, for the height of its global setpoints (REC-2).
        self._home_height = attach_home_height(
            self, [mission.spec for mission in self._sequence]
        )
        # None unless a mission has the time_trial_auto flag on: then the AUTO
        # mission's upload through MAVROS's waypoint plugin (PLT-13).
        self._mission_upload = attach_mission_upload(
            self, [mission.spec for mission in self._sequence]
        )
        # None unless a mission has the survey_search flag on: then the client
        # that starts and stops the localisation pipeline (LOC-3).
        self._localisation_control_client = attach_localisation_control(
            self, [mission.spec for mission in self._sequence]
        )
        # None unless a mission has the survey_revisit flag on: then the
        # tracker's tracks, for the survey's re-visit round (LOC-4).
        self._marker_tracks = attach_tracks(
            self, [mission.spec for mission in self._sequence]
        )
        # None unless a mission has the ekf_source_switching flag on: then the
        # GPS health monitor, fed by its own subscriptions (REC-6).
        self._gps_health = attach_gps_health(
            self, [mission.spec for mission in self._sequence]
        )
        # None unless a mission has the position_step_guard flag on: then the
        # follower of the local position's own steps (position_step.py), fed
        # by its own subscription to the pose.
        self._position_step = attach_position_step(
            self, [mission.spec for mission in self._sequence], self._pose_buffer
        )
        # None unless a mission has the use_target_estimator flag on: then the
        # target estimator (FND-06), fed by its own subscriptions and timer.
        # With the position step guard, its tracks move by the guard's shifts.
        self._target_estimator = attach_target_estimator(
            self,
            [mission.spec for mission in self._sequence],
            self._pose_buffer,
            self._ground_height,
            *(() if self._position_step is None else (self._position_step,)),
        )
        # None unless a mission has the precision_loiter_bridge flag on: then
        # the estimator's bullseye track goes to MAVROS's landing_target plugin
        # for ArduPilot's own precision loiter (CEN-09: a benchmark).
        self._precision_loiter = attach_precision_loiter(
            self,
            [mission.spec for mission in self._sequence],
            self._target_estimator,
            self._pose_buffer,
        )
        # None unless a mission has the time_health_guard flag on: then the
        # stale-data guard's monitor, fed by its own subscriptions.
        self._time_health = attach_time_health(
            self, [mission.spec for mission in self._sequence]
        )
        # None unless a mission has the takeover_latch flag on: then a flight
        # mode autonomy did not ask for stops this executor until it is
        # re-armed by hand (takeover.py).
        self._takeover = attach_takeover(
            self, [mission.spec for mission in self._sequence]
        )
        self._takeover_tick = takeover_tick
        # None unless a mission has the actuation_lock flag on: then the
        # gripper and the drop servo are commanded only from a release state
        # whose gates hold (actuation_lock.py).
        self._actuation_lock = attach_actuation_lock(
            self, [mission.spec for mission in self._sequence]
        )

    def _load_sequence(self):
        module_names = (
            self.get_parameter("mission_modules")
            .get_parameter_value()
            .string_array_value
        )
        import_mission_modules(module_names)
        for module, why in sorted(IMPORT_FAILURES.items()):
            # The fallback: a 2027 mission that cannot be imported is left out and said; the others still load.
            self.get_logger().error(
                f"Mission module {module} could not be imported ({why}): its mission is not offered"
            )

        sequence_file = (
            self.get_parameter("sequence_file")
            .get_parameter_value()
            .string_value
        )
        if not sequence_file:
            raise ValueError("mission_executor.sequence_file parameter is required")

        specs = load_sequence_file(sequence_file)
        feature_overrides = (
            self.get_parameter("feature_overrides")
            .get_parameter_value()
            .string_value
        )
        # Raises, so the executor does not start, on an override for a flag the
        # sequence does not declare or a flag whose dependency is off.
        specs = apply_feature_overrides(specs, feature_overrides)
        if feature_overrides.strip():
            self.get_logger().info(f"Feature overrides: {feature_overrides.strip()}")
        if any_flag_on(specs):
            from .actuation_lock import lock_violations
            from .safety_limits import enforced_violations

            # Empty unless the enforce_safety_limits flag is on: then a configured
            # height that breaks a rule limit stops the executor from starting.
            violations = enforced_violations(specs)
            if violations:
                raise ValueError(
                    "enforce_safety_limits is on and the sequence breaks a safety limit: "
                    + "; ".join(violations)
                )
            # Empty unless the actuation_lock flag is on: then a mission that
            # actuates must have its gated release path on, or its release would
            # be refused in the air.
            unlockable = lock_violations(specs)
            if unlockable:
                raise ValueError(
                    "actuation_lock is on and the sequence cannot be flown locked: "
                    + "; ".join(unlockable)
                )
        missions = [create_mission(spec) for spec in specs]
        for mission in missions:
            self.get_logger().info(
                f"Loaded mission '{mission.name}' ({mission.spec.type_name})"
            )
        return missions

    def _on_mavros_state(self, msg: State) -> None:
        self._mavros_state = msg

    def _on_local_pose(self, msg: PoseStamped) -> None:
        self._local_pose = msg

    def _on_extended_state(self, msg: ExtendedState) -> None:
        self._extended_state = msg

    def _on_global_gps(self, msg: NavSatFix) -> None:
        self._global_gps = msg

    def _on_target_detection(self, msg: PointStamped) -> None:
        self._target_detection = msg

    def _on_image_size(self, msg: PointStamped) -> None:
        self._image_size = (int(msg.point.x), int(msg.point.y))

    def _control_loop(self) -> None:
        if self._takeover is not None and self._takeover_tick(self, self._takeover):
            return  # somebody else has the vehicle: nothing is sent, ticked or asked for

        self._mission_context.publish_managed_setpoints()

        if self._abort_requested:
            self._handle_abort_rtl()
            return

        if self._active_mission is None:
            self._start_next_mission()
            return

        try:
            status = self._active_mission.update(self._mission_context)
        except Exception as exc:
            self.get_logger().error(
                f"Mission '{self._active_mission.name}' raised during update: {exc}"
            )
            status = MissionStatus.FAILURE
        if status in (MissionStatus.RUNNING, MissionStatus.WAITING):
            return

        if status == MissionStatus.SUCCESS:
            self.get_logger().info(f"Mission '{self._active_mission.name}' completed")
            self._safe_on_exit(self._active_mission)
            self._active_mission = None
            self._active_index += 1
            return

        if status in (MissionStatus.FAILURE, MissionStatus.CANCELLED):
            self.get_logger().error(
                f"Mission '{self._active_mission.name}' ended with status {status.name}"
            )
            self._handle_failure_policy(
                self._active_mission,
                self._active_mission.spec.failure_policy,
            )
            return

    def _start_next_mission(self) -> None:
        if self._active_index >= len(self._sequence):
            if not self._done_logged:
                self.get_logger().info("Mission sequence complete")
                self._done_logged = True
            return

        self._active_mission = self._sequence[self._active_index]
        self.get_logger().info(
            f"Starting mission '{self._active_mission.name}' "
            f"({self._active_mission.spec.type_name})"
        )
        try:
            self._active_mission.on_enter(self._mission_context)
        except Exception as exc:
            self.get_logger().error(
                f"Mission '{self._active_mission.name}' failed during on_enter: {exc}"
            )
            self._handle_failure_policy(
                self._active_mission,
                self._active_mission.spec.failure_policy,
            )

    def _handle_abort_rtl(self) -> None:
        rtl_mode = (
            self.get_parameter("abort_rtl_mode")
            .get_parameter_value()
            .string_value
        )
        if self._abort_mode_override is not None:
            rtl_mode = self._abort_mode_override

        if self._mavros_state is not None and self._mavros_state.mode == rtl_mode:
            if not self._done_logged:
                self.get_logger().warn("Abort RTL confirmed by FCU mode")
                self._done_logged = True
            return

        if self._abort_mode_requested:
            return

        if self._abort_mode_future is not None and not self._abort_mode_future.done():
            return

        if not self._mode_client.service_is_ready():
            self.get_logger().warn("Waiting for set_mode service to send abort RTL")
            return

        self.get_logger().warn(f"Mission failure policy triggered abort via {rtl_mode}")
        self._abort_mode_requested = True
        self._abort_mode_future = self._mission_context.request_mode_change(
            rtl_mode,
            self._on_abort_mode_response,
        )

    def _on_abort_mode_response(self, future) -> None:
        try:
            result = future.result()
            if result is None or not result.mode_sent:
                self.get_logger().error("Abort RTL mode request was not accepted")
                self._abort_mode_requested = False
            else:
                self.get_logger().warn("Abort RTL mode request sent")
        except Exception as exc:
            self.get_logger().error(f"Abort RTL request failed: {exc}")
            self._abort_mode_requested = False

    def _safe_on_exit(self, mission) -> None:
        try:
            mission.on_exit(self._mission_context)
        except Exception as exc:
            self.get_logger().error(
                f"Mission '{mission.name}' raised during on_exit: {exc}"
            )

    def _handle_failure_policy(self, mission, policy: MissionFailurePolicy) -> None:
        self._safe_on_exit(mission)
        self._mission_context.clear_all_setpoints()
        self._active_mission = None

        if policy == MissionFailurePolicy.CONTINUE_TO_NEXT:
            self.get_logger().warn(
                f"Mission '{mission.name}' failed; continuing to next mission"
            )
            self._active_index += 1
            return

        self._abort_requested = True


def main() -> None:
    rclpy.init()
    node = MissionExecutorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
