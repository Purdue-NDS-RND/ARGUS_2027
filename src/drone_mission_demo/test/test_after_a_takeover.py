"""OPS-09: what the missions still do once a person has the vehicle, with takeover_latch off (the default, and 2026).

docs/ops/emergency_procedures.md tells the operator to stop the launch at once because of these. If one of them
stops being true, that text is to be read again. The executor's half (it goes on ticking the mission after a mode
nobody asked for) is test_executor_takeover.py.

rclpy and the message packages are the stand-ins from test_package_drop_mission.py.
"""

import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_actuation_states as states  # noqa: E402  (installs the ROS stand-ins)

from drone_mission_core.mission_api import MissionSpec  # noqa: E402
from drone_mission_demo.missions.package_delivery_mission import PackageDeliveryMission, PackageDeliveryState  # noqa: E402
from drone_mission_demo.missions.package_drop_mission import PackageDropMission, PackageDropState  # noqa: E402
from drone_mission_demo.missions.rtl_mission import RTLMission  # noqa: E402

PILOT = SimpleNamespace(connected=True, armed=True, mode="POSHOLD")  # the safety pilot has the vehicle


def taken_over():
    context = states.Context()
    context.mavros_state = PILOT
    context.asked = []
    context.mode_service_ready = lambda: True
    context.request_mode_change = lambda mode, callback=None: context.asked.append(mode)
    return context


def test_the_rtl_mission_asks_for_rtl_over_the_pilots_mode():
    context = taken_over()
    mission = RTLMission(MissionSpec(type_name="rtl", name="rtl", config={}, base_dir=Path(".")))
    mission.on_enter(context)
    for _ in range(5):
        mission.update(context)
    assert context.asked == ["RTL"]


def test_the_delivery_releases_when_the_pilot_lands_it():
    context = taken_over()
    mission = PackageDeliveryMission(states.spec("package_delivery"))
    mission.on_enter(context)
    mission._transition_to(PackageDeliveryState.FINAL_FIXED_COLUMN_DESCENT, context)
    states.run(mission, context)
    assert [command for command, _ in context.sent] == ["gripper"]


def test_the_drop_releases_in_the_pilots_mode():
    context = taken_over()
    mission = PackageDropMission(states.spec("package_drop"))
    mission.on_enter(context)
    mission._transition_to(PackageDropState.DROP_PAYLOAD, context)
    states.run(mission, context)
    assert [command for command, _ in context.sent] == ["sprayer"]
