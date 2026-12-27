"""What reads the node's OPTICAL_FLOW message, as a model for the tests: MAVROS's plugin, then ArduPilot's backend.

Not a test file: test_flow_odometry.py and test_flow_odometry_node.py send their messages through it. Each step is
written from the reader's own source, and nothing here is taken from flow_odometry.py:

  MAVROS (branch ros2), mavros_extras/src/plugins/optical_flow.cpp, send_cb: the three vectors go through
    transform_frame_baselink_aircraft (half a turn about x: y and z change sign; ftf_frame_conversions.cpp) and
    are assigned to the MAVLink fields. flow_x and flow_y are int16, so the double is cut towards zero.
  ArduPilot Copter-4.6.3, libraries/AP_OpticalFlow/AP_OpticalFlow_MAV.cpp: handle_msg adds flow_x, flow_y and
    quality to sums and notes the time the message ARRIVED, on the flight controller's clock; flow_comp_m,
    flow_rate, ground_distance and time_usec are not read. update(), 200 times a second (ArduCopter/Copter.cpp),
    makes one reading of what came since the last: the mean flow times the time between the newest message and
    the newest of the reading before, as radians a second, beside the mean of its own gyro. When that time is not
    between 0 and 0.5 s, the flow and the gyro are both zero and the quality is still the message's.
  The same tag, AP_OpticalFlow_SITL.cpp (ArduPilot's own simulated sensor) and AP_NavEKF3_Measurements.cpp,
    writeOptFlowMeas: a reading is flowRate.x = gyro.x - right / range and flowRate.y = gyro.y + forward / range,
    in the aircraft's forward-right-down, and the filter takes one only with a quality above 0 and both rates
    under 4.2 rad/s.

The flight controller works in 32-bit floats and this in Python's; FLOW_FXSCALER, FLOW_FYSCALER and FLOW_ORIENT_YAW
are taken as 0, which they are in this repo's parameter files.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable, List, Optional, Sequence, Tuple

TIMEOUT_S = 0.5  # OPTFLOW_MAV_TIMEOUT_SEC
UPDATE_HZ = 200  # the scheduler's rate for AP_OpticalFlow::update in ArduCopter
MAX_RATE = 4.2  # rad/s: writeOptFlowMeas takes nothing faster, of the flow or of the gyro


def int16(value: float) -> int:
    """A double assigned to an int16 field, as C++ does it: cut towards zero. Outside the field it is undefined there, so here it is an error."""
    assert math.isfinite(value) and -32768.0 < value < 32768.0, f"{value} does not fit an int16: what MAVROS sends then is undefined"
    return int(value)


def through_mavros(message) -> dict:
    """The MAVLink fields ArduPilot reads, from a mavros_msgs/OpticalFlow given to /mavros/optical_flow/raw/send."""
    quality = message.quality
    assert isinstance(quality, int) and 0 <= quality <= 255, f"quality {quality!r} is not a uint8"
    return {"flow_x": int16(message.flow.x), "flow_y": int16(-message.flow.y), "quality": quality}


@dataclass(frozen=True)
class Reading:
    """One OpticalFlow_state as the backend hands it to the filter."""

    time_s: float
    quality: int
    flow_rate: Tuple[float, float]  # rad/s about the aircraft's x (forward) and y (right)
    body_rate: Tuple[float, float]  # the flight controller's own gyro, the same axes
    messages: int  # how many messages the reading was made from

    @property
    def taken(self) -> bool:
        """Whether the filter uses it (writeOptFlowMeas)."""
        return self.quality > 0 and math.hypot(*self.flow_rate) < MAX_RATE and math.hypot(*self.body_rate) < MAX_RATE

    def velocity(self, height_m: float) -> Tuple[float, float]:
        """(forward, right) in metres a second: what a filter that knows the height takes this reading to mean."""
        return (self.flow_rate[1] - self.body_rate[1]) * height_m, (self.body_rate[0] - self.flow_rate[0]) * height_m


class ApOpticalFlowMav:
    """AP_OpticalFlow_MAV, line for line."""

    def __init__(self) -> None:
        self.flow_sum = [0, 0]
        self.quality_sum = 0
        self.count = 0
        self.latest_frame_us = 0
        self.prev_frame_us = 0
        self.gyro_sum = [0.0, 0.0]
        self.gyro_sum_count = 0

    def handle_msg(self, now_us: int, flow_x: int, flow_y: int, quality: int) -> None:
        self.latest_frame_us = int(now_us)
        self.flow_sum[0] += flow_x
        self.flow_sum[1] += flow_y
        self.quality_sum += quality
        self.count += 1

    def update(self, now_s: float, gyro: Sequence[float]) -> Optional[Reading]:
        if self.gyro_sum_count < 1000:
            self.gyro_sum[0] += gyro[0]
            self.gyro_sum[1] += gyro[1]
            self.gyro_sum_count += 1
        if self.count == 0:
            return None
        quality = self.quality_sum // self.count
        dt = (self.latest_frame_us - self.prev_frame_us) * 1.0e-6
        self.prev_frame_us = self.latest_frame_us
        if 0.0 < dt < TIMEOUT_S:
            flow_rate = (self.flow_sum[0] / self.count * dt, self.flow_sum[1] / self.count * dt)
            body_rate = (self.gyro_sum[0] / self.gyro_sum_count, self.gyro_sum[1] / self.gyro_sum_count)
        else:
            flow_rate, body_rate = (0.0, 0.0), (0.0, 0.0)  # "first frame received in some time so cannot calculate flow values"
        reading = Reading(now_s, quality, flow_rate, body_rate, self.count)
        self.flow_sum, self.quality_sum, self.count = [0, 0], 0, 0
        self.gyro_sum, self.gyro_sum_count = [0.0, 0.0], 0
        return reading


def received(sent: Sequence[Tuple[int, object]], gyro: Callable[[float], Tuple[float, float]] = lambda time_s: (0.0, 0.0), link_s: float = 0.002) -> List[Reading]:
    """Every reading the flight controller makes of messages given as (the moment each left in ns, the message), oldest first.

    `gyro` is the aircraft's roll and pitch rate (about forward and about right, rad/s) at a time in seconds. Each
    message arrives `link_s` after it left; the flight controller updates on its own 5 ms beat, not the sender's.
    """
    if not sent:
        return []
    arrivals = [(leaves_ns * 1.0e-9 + link_s, through_mavros(message)) for leaves_ns, message in sent]
    backend, readings, index = ApOpticalFlowMav(), [], 0
    tick = math.floor(arrivals[0][0] * UPDATE_HZ) - 2
    while index < len(arrivals) or backend.count:
        tick += 1
        now_s = tick / UPDATE_HZ
        while index < len(arrivals) and arrivals[index][0] <= now_s:
            arrives_s, fields = arrivals[index]
            backend.handle_msg(int(arrives_s * 1.0e6), fields["flow_x"], fields["flow_y"], fields["quality"])
            index += 1
        reading = backend.update(now_s, gyro(now_s))
        if reading is not None:
            readings.append(reading)
    return readings


def one_count_mps(height_m: float, between_messages_s: float) -> float:
    """What one count of flow_x or flow_y is worth in metres a second: the field is whole numbers, and the reader multiplies by the time between messages."""
    return height_m * between_messages_s
