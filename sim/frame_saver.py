#!/usr/bin/env python3
"""The downward camera's frames of one stretch of a flight, saved as pictures (a diagnostic). Runs inside the sim container.

  python3 sim/frame_saver.py <run folder>

Started by sim/runner/fly.py beside a flight whose scenario has `save_frames`,
and interrupted when the flight ends:

  save_frames: {after_log: "State: CLIMB -> RETURN", wait_s: 8, seconds: 12, elsewhere_every_s: 1.0}

Every frame of the stretch is saved: it opens `wait_s` after the mission's log
first says `after_log` and lasts `seconds`. With `elsewhere_every_s`, one
frame in that many seconds is saved through the rest of the flight as well.
All of it is counted in the frames' own stamps, which are the camera's (sim)
time: a stretch counted on the wall clock is over before a slow sim reaches
it. The pictures go to <run folder>/frames/<stamp in seconds>.png, as the
camera gave them and without loss, with frames.json beside them (what was
saved, and when the mission's log changed state). They stay under sim/.state
and are never committed.

Which frames are kept is decided by the plain class `Plan`.
"""

from __future__ import annotations

import json
import os
import signal
import sys
import threading
from pathlib import Path
from typing import List, Optional

IMAGE_TOPIC = "/camera/image"
FOLDER = "frames"
REPORT = "frames.json"
KEYS = {"after_log", "wait_s", "seconds", "elsewhere_every_s"}


def wanted(manifest: dict) -> bool:
    return bool(manifest.get("save_frames"))


def check_settings(settings, where: str = "save_frames") -> dict:
    """The scenario's `save_frames` with its defaults filled in. Raises ValueError for what cannot be meant."""
    if not isinstance(settings, dict):
        raise ValueError(f"{where} is a mapping: {{after_log, wait_s, seconds, elsewhere_every_s}}")
    unknown = sorted(str(key) for key in set(settings) - KEYS)
    if unknown:
        raise ValueError(f"{where} has unknown keys: {', '.join(unknown)}")
    after_log = settings.get("after_log")
    if not isinstance(after_log, str) or not after_log.strip():
        raise ValueError(f"{where}.after_log is the text in the mission's log that the stretch is counted from")
    numbers = {}
    for key, default, least in (("wait_s", 0.0, 0.0), ("seconds", 10.0, None), ("elsewhere_every_s", None, None)):
        value = settings.get(key, default)
        if value is None:
            numbers[key] = None
            continue
        if isinstance(value, bool) or not isinstance(value, (int, float)) or (value < least if least is not None else value <= 0.0):
            raise ValueError(f"{where}.{key} must be a number {'of at least ' + format(least, 'g') if least is not None else 'above zero'}, got {value!r}")
        numbers[key] = float(value)
    return {"after_log": after_log, **numbers}


class Plan:
    """Says of each frame whether it is kept, from the frames' stamps and the mission's log lines."""

    def __init__(self, after_log: str, wait_s: float = 0.0, seconds: float = 10.0, elsewhere_every_s: Optional[float] = None) -> None:
        self.after_log, self.wait_s, self.seconds, self.elsewhere_every_s = after_log, float(wait_s), float(seconds), elsewhere_every_s
        self.heard_s: Optional[float] = None  # the stamp of the newest frame when the log said `after_log`
        self._heard_before_a_frame = False
        self._newest_s: Optional[float] = None
        self._last_elsewhere_s: Optional[float] = None

    @property
    def newest_s(self) -> Optional[float]:
        return self._newest_s

    @property
    def start_s(self) -> Optional[float]:
        return None if self.heard_s is None else self.heard_s + self.wait_s

    def heard(self, text: str) -> bool:
        """A line of the mission's log. True if it is the one the stretch is counted from (the first that has the text)."""
        if self.heard_s is not None or self._heard_before_a_frame or self.after_log not in text:
            return False
        if self._newest_s is None:
            self._heard_before_a_frame = True  # counted from the first frame, when it comes
        else:
            self.heard_s = self._newest_s
        return True

    def keep(self, t_s: float) -> Optional[str]:
        """What the frame stamped `t_s` is kept as: "stretch", "elsewhere", or None for a frame that is not kept."""
        if self._heard_before_a_frame and self.heard_s is None:
            self.heard_s = t_s
        self._newest_s = t_s if self._newest_s is None else max(self._newest_s, t_s)
        start = self.start_s
        if start is not None and start <= t_s < start + self.seconds:
            return "stretch"
        if self.elsewhere_every_s is None:
            return None
        if self._last_elsewhere_s is not None and 0.0 <= t_s - self._last_elsewhere_s < self.elsewhere_every_s - 1.0e-9:
            return None
        self._last_elsewhere_s = t_s
        return "elsewhere"


def frame_name(t_s: float) -> str:
    return f"{t_s:012.3f}.png"


def run(run_dir: Path) -> int:
    import cv2
    import numpy as np
    import rclpy
    from rcl_interfaces.msg import Log
    from rclpy.parameter import Parameter
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image

    manifest = json.loads((run_dir / "scenario.json").read_text())
    settings = check_settings(manifest["save_frames"])
    plan = Plan(**settings)
    folder = run_dir / FOLDER
    folder.mkdir(parents=True, exist_ok=True)
    counts = {"frames": 0, "stretch": 0, "elsewhere": 0, "not saved": 0}
    states: List[dict] = []
    lock = threading.Lock()
    rclpy.init()
    node = rclpy.create_node("argus_frame_saver", parameter_overrides=[Parameter("use_sim_time", value=manifest.get("sim_time") is True)])

    def as_bgr(message):
        data = np.frombuffer(message.data, dtype=np.uint8)
        channels = {"bgr8": 3, "rgb8": 3, "bgra8": 4, "rgba8": 4, "mono8": 1}.get(message.encoding)
        if channels is None:
            raise ValueError(f"an image encoded as {message.encoding}")
        image = data.reshape(message.height, message.step)[:, : message.width * channels].reshape(message.height, message.width, channels)
        if channels == 1:
            return image[:, :, 0]
        image = image[:, :, :3]
        return image[:, :, ::-1] if message.encoding.startswith("rgb") else image

    def on_image(message) -> None:
        t_s = message.header.stamp.sec + message.header.stamp.nanosec * 1.0e-9
        with lock:
            counts["frames"] += 1
            kept = plan.keep(t_s)
            if kept is None:
                return
            try:
                saved = cv2.imwrite(str(folder / frame_name(t_s)), np.ascontiguousarray(as_bgr(message)))
            except (ValueError, cv2.error) as error:
                saved = False
                if not counts["not saved"]:
                    print(f"frame saver: a frame was not saved: {error}", flush=True)
            counts[kept if saved else "not saved"] += 1
            if saved and kept == "stretch" and counts["stretch"] == 1:
                print(f"frame saver: the stretch's first frame, at {t_s:.3f} s", flush=True)

    def on_log(message) -> None:
        if message.name != "mission_executor":
            return
        with lock:
            if plan.heard(message.msg):
                print(f"frame saver: the log said '{plan.after_log}' at frame time {plan.newest_s}: every frame is saved from {plan.wait_s:g} s after it, for {plan.seconds:g} s", flush=True)
            if "State:" in message.msg:
                states.append({"t_s": plan.newest_s, "text": message.msg})

    # Every frame of the stretch is wanted: a queue of a second's frames, so that none is dropped while a picture is written.
    node.create_subscription(Image, IMAGE_TOPIC, on_image, QoSProfile(depth=30, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT))
    node.create_subscription(Log, "/rosout", on_log, 200)
    stopping = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stopping.set())
    signal.signal(signal.SIGTERM, lambda *_: stopping.set())
    print(f"frame saver: frames of {IMAGE_TOPIC} into {folder}, the stretch after '{plan.after_log}'", flush=True)
    while not stopping.is_set():
        rclpy.spin_once(node, timeout_sec=0.2)  # the node answers for its parameters: sim/time_check.py asks every node for use_sim_time
    report = {**settings, "heard_s": plan.heard_s, "start_s": plan.start_s, **counts, "states": states}
    (run_dir / REPORT).write_text(json.dumps(report, indent=1) + "\n")
    print(f"frame saver: {counts['frames']} frames came, {counts['stretch']} saved in the stretch and {counts['elsewhere']} outside it, {counts['not saved']} not saved", flush=True)
    return 0 if counts["stretch"] else 1


def main(argv: Optional[List[str]] = None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 1:
        print(__doc__)
        return 2
    return run(Path(argv[0]))


if __name__ == "__main__":
    code = main()
    sys.stdout.flush()
    os._exit(code)
