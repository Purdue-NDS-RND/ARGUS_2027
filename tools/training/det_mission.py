"""What a detector gives the mission: a logged survey replayed through the flight's own pipeline (DAT-05). No ROS.

A YAML file names the surveys and where their markers lay (DAT-10's tape and
stakes, as latitude and longitude):

  camera_mode: <the sensor mode, argus_camera modes.yaml>
  airframe: <the airframe, argus_camera robot.yaml>
  flights:
    2027-03-13-f1:
      folder: f1            # the survey's frame log (frames, index.jsonl, flight_record.jsonl, live_tracks.json), from this file
      markers: [{latitude: 40.0, longitude: -86.0, digit: 3}, ...]

  full     the replay as the flight's own pass, each frame shrunk once: the in-flight list
  tiled    the replay as the second pass, tiled
  merged   the first with the second merged into it, as tools/second_pass.py does: the merged list

The replay uses every logged frame that has a pose, so `full` is what this
detector would have listed from the frames that were logged; the list the flight itself
made, with the detector it flew, is scored beside it (`flown_list`). The
report has the sha256 of this file and of each log's index and record.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

REPO = Path(__file__).resolve().parents[2]
for folder in (REPO / "tools", *(REPO / "src" / package for package in ("argus_localisation", "drone_mission_core", "argus_camera"))):
    if str(folder) not in sys.path:
        sys.path.append(str(folder))

FOUND_WITHIN_M = 2.0  # a listed marker this near a laid one is that marker; further off it is a false one
MIN_FRAMES = 3
ALL_THE_TIME_S = 1.0e9  # no budget: every logged frame is looked at

Truth = Tuple[float, float, Optional[int]]  # east, north in the flight's local frame, digit


class MissionError(RuntimeError):
    """The logged flights could not be scored. The message says why."""


def load(path: Any) -> Dict[str, Any]:
    import yaml

    try:
        truth = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        for flight in truth["flights"].values():
            for marker in flight["markers"]:
                float(marker["latitude"]), float(marker["longitude"]), int(marker["digit"])
            if not flight["folder"] or not flight["markers"]:
                raise ValueError("a flight has no folder or no markers")
        if not truth["flights"] or not truth["camera_mode"] or not truth["airframe"]:
            raise ValueError("camera_mode, airframe and flights are needed")
    except (OSError, ValueError, KeyError, TypeError, AttributeError, yaml.YAMLError) as error:
        raise MissionError(f"{Path(path).name} does not say where the markers lay ({type(error).__name__}: {error})") from error
    return truth


def stamps(truth_path: Any, flight: Dict[str, Any]) -> set:
    """The capture stamps of a logged survey's frames."""
    from argus_localisation.second_pass import read_index

    return {int(record["capture_ns"]) for record in read_index(Path(truth_path).parent / flight["folder"])}


def _pair(tracks: Sequence[Any], truths: Sequence[Truth]) -> Tuple[List[Any], List[Tuple[Any, Truth]]]:
    """(the markers listed, each laid marker that one of them is, with it)."""
    import numpy as np
    from argus_localisation.second_pass import LISTED
    from drone_mission_core.assignment import assign_gated

    listed = [track for track in tracks if track.class_id == "marker" and track.state in LISTED and not track.outside]
    if not listed or not truths:
        return listed, []
    apart = np.array([[math.hypot(track.reported_east_m - east, track.reported_north_m - north) for east, north, _digit in truths] for track in listed])
    return listed, [(listed[row], truths[column]) for row, column in assign_gated(apart, FOUND_WITHIN_M)]


def _summary(flights: Sequence[Tuple[Sequence[Any], Sequence[Truth]]], digits_read: bool) -> Dict[str, Any]:
    markers = seen = false = 0
    digits = {"right": 0, "wrong": 0, "unread": 0}
    errors: List[float] = []
    spread: List[float] = []  # squared, about each flight's own mean offset
    for tracks, truths in flights:
        listed, pairs = _pair(tracks, truths)
        markers += len(truths)
        false += len(listed) - len(pairs)
        seen += sum(track.sightings >= MIN_FRAMES for track, _truth in pairs)
        offsets = [(track.reported_east_m - truth[0], track.reported_north_m - truth[1]) for track, truth in pairs]
        errors += [math.hypot(*offset) for offset in offsets]
        if len(offsets) > 1:  # one marker says nothing about what is common to a flight's markers
            east, north = (sum(values) / len(offsets) for values in zip(*offsets))
            spread += [(a - east) ** 2 + (b - north) ** 2 for a, b in offsets]
        for track, truth in pairs:
            digits["unread" if track.digit < 0 else "right" if track.digit == truth[2] else "wrong"] += 1
    errors.sort()
    middle = len(errors) // 2
    return {
        "markers": markers, "found": len(errors), "seen_in_3_frames": seen, "seen_fraction": seen / markers if markers else None, "false_markers": false,
        "digits": digits if digits_read else None,
        "position_error_m": None if not errors else {
            "median": errors[middle] if len(errors) % 2 else (errors[middle - 1] + errors[middle]) / 2.0, "worst": errors[-1], "rms": math.sqrt(sum(error * error for error in errors) / len(errors)),
            "rms_less_common_offset": math.sqrt(sum(spread) / len(spread)) if spread else None},
    }  # fmt: skip


def score(tracks: Sequence[Any], truths: Sequence[Truth], digits_read: bool) -> Dict[str, Any]:
    """One flight's list against where its markers lay."""
    return _summary([(tracks, truths)], digits_read)


def _replay(folder: Path, camera: Any, mount: Any, detector: Any, digits: Any, settings: Dict[str, Any], tiled: bool, mode: str) -> List[Any]:
    import cv2
    import second_pass as tool  # tools/second_pass.py
    from argus_localisation import second_pass

    chain, poses, ground, tracker, votes = tool.build_chain(camera, mount, detector, digits, unique_ids=settings["digit_ids_unique"], median_positions=settings["median_positions"],
                                                            min_confidence=settings["digit_min_confidence"], ground_below_home_m=settings["ground_below_home_m"])  # fmt: skip
    chain.tiling = tiled
    result = second_pass.SecondPass(chain, poses, ground, cv2.imread).run(folder, budget_s=ALL_THE_TIME_S, mode=mode)
    if result.faults or result.frames_unreadable or not result.frames_looked_at:
        raise MissionError(f"{folder.name} could not be replayed whole: {result.summary()}{'; ' + '; '.join(result.faults) if result.faults else ''}")
    if votes is not None:
        votes.settle()
    return second_pass.kept(tracker.tracks(), votes, source="second pass" if tiled else "live")


def evaluate(truth_path: Any, detector: Any, mode: str, digit_model: Any = None) -> Dict[str, Any]:
    """The lists this detector gives for the logged flights, against where the markers lay."""
    from argus_localisation import second_pass
    from argus_localisation.model_registry import sha256_of
    from drone_mission_core.frame_projection import load_camera
    from drone_mission_core.target_access import latlon_to_local_enu

    truth = load(truth_path)
    camera, mount = load_camera(truth["camera_mode"], truth["airframe"])
    digits = None
    if digit_model:
        from argus_localisation import digit_reader

        digits = digit_reader.load_onnx(digit_model)
    made, flown, logs = [], [], {}
    for name, flight in truth["flights"].items():
        folder = Path(truth_path).parent / flight["folder"]
        live, origin, settings = second_pass.load_live_tracks(folder / second_pass.LIVE_TRACKS_NAME)
        if origin is None:
            raise MissionError(f"{name} left no origin for its local frame: its markers cannot be placed in it")
        places = [latlon_to_local_enu(float(marker["latitude"]), float(marker["longitude"]), *origin, 0.0, 0.0) for marker in flight["markers"]]
        if None in places:
            raise MissionError(f"{name}: a marker's latitude and longitude are not a place")
        truths = [(*place, int(marker["digit"])) for place, marker in zip(places, flight["markers"])]
        passes = {tiled: _replay(folder, camera, mount, detector, digits, settings, tiled, truth["camera_mode"]) for tiled in (False, True) if mode in ("merged", "tiled" if tiled else "full")}
        tracks = second_pass.merge(passes[False], passes[True], unique_ids=settings["digit_ids_unique"]) if mode == "merged" else next(iter(passes.values()))
        logs[str(name)] = {part: sha256_of(folder / part) for part in (second_pass.INDEX_NAME, second_pass.RECORD_NAME)}
        made.append((tracks, truths))
        flown.append((live, truths))
    return {"flights": sorted(map(str, truth["flights"])), "mode": mode, "truth_sha256": sha256_of(truth_path), "logs": logs, "found_within_m": FOUND_WITHIN_M, **_summary(made, digits is not None), "flown_list": _summary(flown, True)}
