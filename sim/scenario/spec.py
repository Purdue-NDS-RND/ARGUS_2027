"""Read and check a scenario file. No ROS, no Gazebo.

Checks that need other files (the site, the shipped sequence, the judge's
settings) happen in build.py; here the scenario's own shape is checked, so a
typo is an error that names the key and never a silently ignored setting.
"""

from __future__ import annotations

import sys
from dataclasses import dataclass, field
import re
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import frame_saver  # noqa: E402  (sim/frame_saver.py: what save_frames may hold)
import inject  # noqa: E402  (sim/inject.py: what a GPS event may be)
import sensor_profiles  # noqa: E402  (sim/sensor_profiles.py: the camera profiles)

KEYS = {
    "description", "mission", "site", "seed", "timeout_s", "sequence", "params", "launch",
    "config", "targets", "payload", "bucket", "coordinate_error", "flags", "node_flags", "node_params", "objects", "waypoints",
    "wind", "gps_events", "sun", "sensor_profile", "sitl_params", "judge", "list_file", "driver", "sim_time",
    "sensor_check", "truth_poses", "dds_profile", "survey", "expect_log", "grab_refusals", "forbid_log", "fc_scripts", "preflight",
    "axis_bars", "save_frames",
}  # fmt: skip
REQUIRED = ("mission", "site")
# Fast DDS profiles a scenario may ask for (`dds_profile`): sim/config/fastdds_<name>.xml. Asked for only by
# scenarios that carry large camera frames; everything else runs on the built-in transports.
DDS_PROFILES = ("large_frames",)

# Tools that fly the vehicle themselves, in place of a mission launch, with
# the settings each takes. fence_check: sim/fence_check.py.
DRIVERS = {
    "fence_check": {"speed_mps", "height_m"},
    "hover": {"height_m", "hold_s"},
    # PLT-08: trip one of the baseline's failsafes and measure the answer (sim/failsafe_check.py).
    "failsafe_check": {"failsafe", "height_m"},
    # PLT-09: stop the setpoints and time the flight controller's watchdog (sim/watchdog_check.py).
    "watchdog_check": {"height_m"},
    # REC-8's check of the recovery sim itself: grab the bucket, lift it, bring it back.
    "recovery_check": {"height_m", "lift_m", "carry_speed_mps", "shaped", "attach_check", "return_frame", "return_target", "set_down_rule"},  # REC-4: shaping, attach check. REC-7: the way back's frame, the set-down by rule
}
FAILSAFES = ("battery", "radio", "ground_station")  # what failsafe_check can trip (sim/failsafe_check.py WATCHED)
DRIVER_PORT = 14554  # a driver that flies beside the payload bridge has a MAVLink port of its own: the bridge has the tools port

OBJECT_KINDS = {
    "bullseye": {"size_m", "rings"},
    "marker": {"digit", "size_m"},
    "x_mat": {"size_m", "arm_width_m"},
    "home_tag": {"size_m"},  # the home marker (REC-7b): an AprilTag 36h11 of id 0, lying flat
    "bucket": {"mass_kg", "diameter_m", "height_m"},
    "payload": {"mass_kg", "size_m"},
}
OBJECT_COMMON = {"name", "kind", "at", "on_top_of", "carried", "heading_deg"}

# SIM-03's wind levels: mean speed, gust and one discrete gust, in m/s.
WIND_LEVELS = {
    "calm": (0.0, 0.0, 0.0),
    "moderate": (4.0, 1.0, 0.0),
    "strong": (7.0, 2.0, 3.0),
}
WIND_KEYS = {"level", "mean_mps", "gust_mps", "discrete_gust_mps", "direction_deg"}

# Camera and vehicle variants: the profiles sim/sensor_profiles.py generates from one template (SIM-05).
# mass_kg: the Iris's links as the sim's models give them (base 1.5, IMU 0.15, four rotors of 0.025, the camera
# 0.005; the flow camera's 0.005 more is not counted). cda_m2: its drag area for the wind (SIM-03), 0.08 m2 until
# the hover test on our airframe (DAT-10). min_rate_hz: the frame rate, in sim time, a flight's sensor check
# holds the profile's camera to (survey: 8 of its 10 Hz), or None.
MIN_RATE_HZ = {"survey": 8.0}
MIN_REAL_TIME_FACTOR = 0.8  # and the real-time factor such a flight must keep
SENSOR_PROFILES = {
    name: {
        "model": profile["model"],
        "bridge": profile["bridge"],
        "mass_kg": 1.755,
        "cda_m2": 0.08,
        "min_rate_hz": MIN_RATE_HZ.get(name),
        "flow_camera": profile["flow"],
        "headless_only": profile["headless_only"],
        # The recovery vehicle's hook (REC-8): the link a bucket is joined to, and where its tip hangs under the body.
        "hook": {"link": sensor_profiles.HOOK["link"], "offset_m": list(sensor_profiles.hook_offset_m(name))} if profile["hook"] else None,
    }
    for name, profile in sensor_profiles.PROFILES.items()
}

def _grab_refusals(data: dict, where) -> int:
    """`grab_refusals`: a whole number of grabs for the payload bridge to refuse; only a scenario with a bucket has grabs."""
    count = data.get("grab_refusals", 0)
    if isinstance(count, bool) or not isinstance(count, int) or count < 0:
        raise BuildError(f"{where}: grab_refusals is a whole number of grabs to refuse, 0 or more, got {count!r}")
    if count and data.get("bucket") is None:
        raise BuildError(f"{where}: grab_refusals needs a `bucket:` for the grabs to be of")
    return count


COORDINATE_ERROR_FORMS = ({"east_m", "north_m"}, {"radius_m"}, {"max_radius_m"})


class BuildError(ValueError):
    """A scenario that cannot be built. The message names what is wrong."""


@dataclass(frozen=True)
class Scenario:
    path: Path
    name: str
    mission: str
    site: str
    seed: int
    timeout_s: float
    sequence: str | None  # None when a driver flies the vehicle
    params: str | None
    launch: str | None
    config: dict
    targets: dict
    payload: str | None  # the object the mission carries; other payload-kind objects are just things on the field
    bucket: str | None  # the object recovery must bring back
    coordinate_error: dict
    flags: dict
    node_flags: dict
    node_params: dict  # other values for parameters of a node that the shipped params file holds, with the flags on: {node: {parameter: value}}
    objects: list
    waypoints: dict | None
    survey: dict | None  # a survey mission's search area, in metres from the take-off point (LOC-3)
    expect_log: list  # text the mission's log must contain when the flight is flown with the scenario's flags on
    forbid_log: list  # text it must not contain then
    fc_scripts: list  # Lua scripts the flight controller runs (repo paths), in both variants: SITL loads them at start
    preflight: dict  # {} or {"expect": "GO"|"NO-GO", "failed": [...], "cameras": {topic: Hz}}: the preflight is run before the flight and must say this; with "go", the GO command starts the flight
    wind: dict
    gps_events: list
    sun: dict | None  # None: the base world's light, as in the 2026 sim
    sensor_profile: str
    sitl_params: dict
    judge: dict
    list_file: str | None = None  # where the mission writes its judges' list (localisation)
    driver: dict | None = None  # {"tool": ..., settings}: flies the vehicle in place of a mission launch
    grab_refusals: int = 0  # the payload bridge attaches nothing on the first this-many grabs inside its envelope (REC-8, run R6)
    sim_time: bool = False  # variant on runs the whole sim on Gazebo's clock (FND-03); off is wall time, as in 2026
    sensor_check: bool = False  # the flight is run beside sim/sensor_check.py and must pass it (SIM-05)
    truth_poses: bool = False  # true poses go out on /sim/truth/poses during the flight (sim/truth_poses.py)
    dds_profile: Optional[str] = None  # a Fast DDS profile for the run's container (sim/config/fastdds_<name>.xml), or None: the built-in transports
    axis_bars: bool = True  # false: the run's world is without the base world's three axis bars at the origin (they stand on whatever lies at the takeoff point)
    save_frames: Optional[dict] = None  # {after_log, wait_s, seconds, elsewhere_every_s}: sim/frame_saver.py saves the camera's frames of that stretch (a diagnostic), or None
    description: str = ""
    extra: dict = field(default_factory=dict)


def _mapping(data: dict, key: str, where: str) -> dict:
    value = data.get(key) or {}
    if not isinstance(value, dict):
        raise BuildError(f"{where}: {key} must be a mapping")
    return value


PREFLIGHT_CHECKS = ("params", "fence", "gps", "ekf", "rangefinder", "cameras", "engine", "timesync", "disk", "battery", "profile", "actuators")  # drone_utils/preflight.py CHECKS
GO_DETECTORS = ("none", "target_cv")
PROFILES = Path(__file__).resolve().parents[2] / "profiles"
ATTEMPT_PORT = 14556  # and one for pulling the flight controller's log after the landing (PLT-12)
ATTEMPT_MISSIONS = ("localisation", "drop", "delivery", "recovery", "waypoint_navigation", "time_trial", "geofence")  # tools/bundle_attempt.py EXPECTED
PREFLIGHT_PORT = 14555  # a MAVLink output of its own, for the preflight's reading of the flight controller's parameters


def _preflight(data: dict, where: str) -> dict:
    """The scenario's `preflight`: what the preflight must say before this flight. {} when it is not asked for."""
    wanted = _mapping(data, "preflight", where)
    if not wanted:
        return {}
    extra = sorted(set(wanted) - {"expect", "failed", "cameras", "go"})
    if extra:
        raise BuildError(f"{where}: preflight has unknown setting(s) {', '.join(map(str, extra))}")
    if wanted.get("expect") not in ("GO", "NO-GO"):
        raise BuildError(f"{where}: preflight.expect is GO or NO-GO")
    failed = wanted.get("failed") or []
    if not isinstance(failed, list) or not all(name in PREFLIGHT_CHECKS for name in failed) or (wanted["expect"] == "GO") != (not failed):
        raise BuildError(f"{where}: preflight.failed lists the checks that must be NO-GO (of: {', '.join(PREFLIGHT_CHECKS)}): none with GO, at least one with NO-GO")
    cameras = wanted.get("cameras") or {}
    if not isinstance(cameras, dict) or not all(isinstance(topic, str) and topic.startswith("/") and isinstance(hz, (int, float)) and not isinstance(hz, bool) and hz > 0 for topic, hz in cameras.items()):
        raise BuildError(f"{where}: preflight.cameras maps an image topic to the rate it must have, in Hz")
    checked = {"expect": wanted["expect"], "failed": list(failed), "cameras": {topic: float(hz) for topic, hz in cameras.items()}}
    if "go" in wanted:
        # The flight is started by the GO command (tools/go.py, PLT-07), which runs the preflight itself and
        # launches only on GO: {profile: <a committed profile's name>, detector: none | target_cv}.
        go = wanted["go"]
        if not isinstance(go, dict) or set(go) - {"profile", "detector", "attempt"} or not isinstance(go.get("profile"), str) or go.get("detector", "none") not in GO_DETECTORS:
            raise BuildError(f"{where}: preflight.go has profile (a name under profiles/) and detector ({' or '.join(GO_DETECTORS)})")
        # attempt: <slot>: the GO command records the flight's bag, and after the landing the flight controller's
        # log is pulled and the attempt's bundle is made and checked (PLT-12; sim/attempt_check.py).
        slot = go.get("attempt")
        if slot is not None and not (isinstance(slot, (str, int)) and not isinstance(slot, bool) and re.fullmatch(r"[a-z0-9][a-z0-9_]*", str(slot))):
            raise BuildError(f"{where}: preflight.go.attempt is the attempt's slot: a number or a short name (lower case, digits, underscores)")
        if not (PROFILES / f"{go['profile']}.yaml").is_file():
            raise BuildError(f"{where}: preflight.go.profile names '{go['profile']}', and there is no profiles/{go['profile']}.yaml")
        checked["go"] = {"profile": go["profile"], "detector": go.get("detector", "none"), "attempt": None if slot is None else str(slot)}
    return checked


def _check_object(item, index: int, where: str) -> dict:
    if not isinstance(item, dict):
        raise BuildError(f"{where}: objects[{index}] must be a mapping")
    name, kind = item.get("name"), item.get("kind")
    if not isinstance(name, str) or not name:
        raise BuildError(f"{where}: objects[{index}] has no name")
    if kind not in OBJECT_KINDS:
        raise BuildError(f"{where}: object '{name}' has unknown kind {kind!r} (kinds: {', '.join(sorted(OBJECT_KINDS))})")
    unknown = sorted(str(key) for key in set(item) - OBJECT_COMMON - OBJECT_KINDS[kind])
    if unknown:
        raise BuildError(f"{where}: object '{name}' ({kind}) has unknown key(s) {', '.join(unknown)}")
    places = [key for key in ("at", "on_top_of", "carried") if key in item]
    if len(places) != 1:
        raise BuildError(f"{where}: object '{name}' needs exactly one of 'at', 'on_top_of' and 'carried'")
    if "carried" in item and (item["carried"] is not True or kind != "payload"):
        raise BuildError(f"{where}: object '{name}': only a payload can be carried, and it is 'carried: true'")
    if "at" in item:
        at = item["at"]
        fixed = isinstance(at, dict) and set(at) == {"east_m", "north_m"}
        random = isinstance(at, dict) and set(at) == {"random"} and isinstance(at["random"], dict)
        if random:
            extra = sorted(set(at["random"]) - {"area", "min_separation_m", "margin_m"})
            if extra or "area" not in at["random"]:
                raise BuildError(f"{where}: object '{name}': random placement takes area, min_separation_m and margin_m")
        elif not fixed:
            raise BuildError(f"{where}: object '{name}': 'at' is {{east_m, north_m}} or {{random: {{area: ...}}}}")
    return item


def _role(data: dict, kind: str, objects: list, where: str) -> str | None:
    """The object named as the mission's payload or bucket; it must be one of that kind."""
    name = data.get(kind)
    if name is None:
        return None
    match = next((item for item in objects if item["name"] == name), None)
    if match is None:
        raise BuildError(f"{where}: {kind}: there is no object named '{name}'")
    if match["kind"] != kind:
        raise BuildError(f"{where}: {kind}: object '{name}' is a {match['kind']}, not a {kind}")
    return str(name)


def _check_wind(wind: dict, where: str) -> dict:
    unknown = sorted(set(wind) - WIND_KEYS)
    if unknown:
        raise BuildError(f"{where}: wind has unknown key(s) {', '.join(unknown)}")
    level = wind.get("level", "calm")
    if level not in WIND_LEVELS:
        raise BuildError(f"{where}: unknown wind level '{level}' (levels: {', '.join(WIND_LEVELS)})")
    mean, gust, discrete = WIND_LEVELS[level]
    return {
        "level": level,
        "mean_mps": float(wind.get("mean_mps", mean)),
        "gust_mps": float(wind.get("gust_mps", gust)),
        "discrete_gust_mps": float(wind.get("discrete_gust_mps", discrete)),
        "direction_deg": float(wind.get("direction_deg", 0.0)),
    }


def parse_scenario(data, path: Path) -> Scenario:
    where = str(path)
    if not isinstance(data, dict):
        raise BuildError(f"{where}: expected a mapping")
    unknown = sorted(str(key) for key in set(data) - KEYS)
    if unknown:
        raise BuildError(f"{where}: unknown key(s) {', '.join(unknown)}")
    for key in REQUIRED:
        if not data.get(key):
            raise BuildError(f"{where}: missing '{key}'")

    driver = data.get("driver")
    mission_keys = ("sequence", "params", "launch", "config", "targets", "flags", "node_flags", "node_params", "waypoints", "survey")
    if driver is None:
        for key in ("sequence", "params"):
            if not data.get(key):
                raise BuildError(f"{where}: missing '{key}'")
    else:
        if not isinstance(driver, dict) or driver.get("tool") not in DRIVERS:
            raise BuildError(f"{where}: driver needs a tool, one of: {', '.join(DRIVERS)}")
        if driver["tool"] == "failsafe_check" and driver.get("failsafe") not in FAILSAFES:
            raise BuildError(f"{where}: driver failsafe_check needs a failsafe, one of: {', '.join(FAILSAFES)}")
        extra = sorted(str(key) for key in set(driver) - {"tool"} - DRIVERS[driver["tool"]])
        if extra:
            raise BuildError(f"{where}: driver {driver['tool']} has unknown setting(s) {', '.join(extra)}")
        used = [key for key in mission_keys if data.get(key)]
        if used:
            raise BuildError(f"{where}: a scenario with a driver flies no mission sequence, so it cannot have {', '.join(used)}")

    objects = data.get("objects") or []
    if not isinstance(objects, list):
        raise BuildError(f"{where}: objects must be a list")
    objects = [_check_object(item, index, where) for index, item in enumerate(objects)]
    names = [item["name"] for item in objects]
    for name in names:
        if names.count(name) > 1:
            raise BuildError(f"{where}: two objects are named '{name}'")

    coordinate_error = _mapping(data, "coordinate_error", where)
    if coordinate_error and set(coordinate_error) not in COORDINATE_ERROR_FORMS:
        raise BuildError(f"{where}: coordinate_error is {{east_m, north_m}}, {{radius_m}} or {{max_radius_m}}, got {sorted(coordinate_error)}")

    gps_events = data.get("gps_events") or []
    if not isinstance(gps_events, list):
        raise BuildError(f"{where}: gps_events must be a list")
    try:
        inject.check_events(gps_events)  # each has a time, a kind the injector knows and only that kind's settings
    except inject.InjectError as error:
        raise BuildError(f"{where}: {error}") from None

    sun = _mapping(data, "sun", where)
    if set(sun) - {"elevation_deg", "azimuth_deg"}:
        raise BuildError(f"{where}: sun takes elevation_deg and azimuth_deg")

    waypoints = data.get("waypoints")
    if waypoints is not None:
        if not isinstance(waypoints, dict) or set(waypoints) != {"mission", "points"} or not isinstance(waypoints["points"], list):
            raise BuildError(f"{where}: waypoints is {{mission: <name in the sequence>, points: [...]}}")
        for index, point in enumerate(waypoints["points"]):
            if not isinstance(point, dict) or not {"east_m", "north_m", "height_m"} <= set(point):
                raise BuildError(f"{where}: waypoints.points[{index}] needs east_m, north_m and height_m")

    survey = data.get("survey")
    if survey is not None:
        if not isinstance(survey, dict) or not {"mission", "area"} <= set(survey) or set(survey) - {"mission", "area", "boundary"}:
            raise BuildError(f"{where}: survey is {{mission: <name in the sequence>, area: [corners], boundary: true or false}}")
        area = survey["area"]
        if not isinstance(area, list) or len(area) < 3 or not all(isinstance(c, dict) and {"east_m", "north_m"} <= set(c) for c in area):
            raise BuildError(f"{where}: survey.area needs at least three corners, each with east_m and north_m")
        if not isinstance(survey.get("boundary", False), bool):
            raise BuildError(f"{where}: survey.boundary must be true or false")

    sim_time = data.get("sim_time", False)
    if not isinstance(sim_time, bool):
        raise BuildError(f"{where}: sim_time must be true or false, got {sim_time!r}")

    sensor_profile = data.get("sensor_profile", "delivery")
    if sensor_profile not in SENSOR_PROFILES:
        raise BuildError(f"{where}: sensor_profile '{sensor_profile}' does not exist (profiles: {', '.join(SENSOR_PROFILES)})")
    for key in ("sensor_check", "truth_poses"):
        if not isinstance(data.get(key, False), bool):
            raise BuildError(f"{where}: {key} must be true or false, got {data[key]!r}")
    if not isinstance(data.get("axis_bars", True), bool):
        raise BuildError(f"{where}: axis_bars must be true or false, got {data['axis_bars']!r}")
    save_frames = None
    if data.get("save_frames") is not None:
        try:
            save_frames = frame_saver.check_settings(data["save_frames"])
        except ValueError as error:
            raise BuildError(f"{where}: {error}") from error
    expect_log = data.get("expect_log") or []
    if not isinstance(expect_log, list) or not all(isinstance(line, str) and line.strip() for line in expect_log):
        raise BuildError(f"{where}: expect_log is a list of pieces of text the mission's log must contain")
    forbid_log = data.get("forbid_log") or []
    if not isinstance(forbid_log, list) or not all(isinstance(line, str) and line.strip() for line in forbid_log):
        raise BuildError(f"{where}: forbid_log is a list of pieces of text the mission's log must not contain")
    fc_scripts = data.get("fc_scripts") or []
    if not isinstance(fc_scripts, list) or not all(isinstance(name, str) and name.endswith(".lua") for name in fc_scripts):
        raise BuildError(f"{where}: fc_scripts is a list of .lua files, as paths from the repo's top")

    dds_profile = data.get("dds_profile")
    if dds_profile is not None and dds_profile not in DDS_PROFILES:
        raise BuildError(f"{where}: dds_profile '{dds_profile}' does not exist (profiles: {', '.join(DDS_PROFILES)})")

    return Scenario(
        path=path,
        name=path.stem,
        mission=str(data["mission"]),
        site=str(data["site"]),
        seed=int(data.get("seed", 1)),
        timeout_s=float(data.get("timeout_s", 600.0)),
        sequence=None if driver is not None else str(data["sequence"]),
        params=None if driver is not None else str(data["params"]),
        launch=data.get("launch"),
        config=_mapping(data, "config", where),
        targets=_mapping(data, "targets", where),
        payload=_role(data, "payload", objects, where),
        bucket=_role(data, "bucket", objects, where),
        grab_refusals=_grab_refusals(data, where),
        coordinate_error=coordinate_error,
        flags=_mapping(data, "flags", where),
        node_flags=_mapping(data, "node_flags", where),
        node_params=_mapping(data, "node_params", where),
        objects=objects,
        waypoints=waypoints,
        survey=survey,
        expect_log=list(expect_log),
        forbid_log=list(forbid_log),
        fc_scripts=list(fc_scripts),
        preflight=_preflight(data, where),
        wind=_check_wind(_mapping(data, "wind", where), where),
        gps_events=gps_events,
        sun={"elevation_deg": float(sun.get("elevation_deg", 60.0)), "azimuth_deg": float(sun.get("azimuth_deg", 180.0))} if sun else None,
        sensor_profile=sensor_profile,
        sitl_params=_mapping(data, "sitl_params", where),
        judge=_mapping(data, "judge", where),
        list_file=None if data.get("list_file") is None else str(data["list_file"]),
        driver=driver,
        sim_time=sim_time,
        sensor_check=data.get("sensor_check", False),
        truth_poses=data.get("truth_poses", False),
        dds_profile=dds_profile,
        axis_bars=data.get("axis_bars", True),
        save_frames=save_frames,
        description=str(data.get("description", "")),
    )


def load_scenario(path) -> Scenario:
    import yaml

    path = Path(path)
    try:
        data = yaml.safe_load(path.read_text())
    except (OSError, yaml.YAMLError) as error:
        raise BuildError(f"{path}: {error}") from error
    return parse_scenario(data, path)
