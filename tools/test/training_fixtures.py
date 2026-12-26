"""What the training-pipeline tests share: 4K frames drawn here, and a master label file about them. Nothing is read from disk."""

import json
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "tools" / "training"), str(ROOT / "tools")] + [str(ROOT / "src" / name) for name in ("argus_localisation", "drone_mission_core", "argus_camera")]

import synth_targets  # noqa: E402

WIDTH, HEIGHT = 3840, 2160
K = [2300.0, 0.0, 1920.0, 0.0, 2300.0, 1080.0, 0.0, 0.0, 1.0]


def ground(seed):
    """A 4K frame of blotches: two seeds are nothing like each other, to the eye or to a perceptual hash."""
    blotches = np.random.default_rng(seed).integers(60, 200, (9, 16, 3), dtype=np.uint8)
    return cv2.resize(blotches, (WIDTH, HEIGHT), interpolation=cv2.INTER_CUBIC)


def square(cx, cy, side, rotation_deg=0.0):
    """A square's corners, clockwise from the top left as its digit stands, turned clockwise in the picture."""
    angle, half = np.radians(rotation_deg), side / 2.0
    turn = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
    return (np.array([[-half, -half], [half, -half], [half, half], [-half, half]]) @ turn.T + [cx, cy]).tolist()


def draw_marker(image, corners, digit=3, kind=synth_targets.NumberedMarker):
    """The marker drawn on the frame with its corners where the label says they are."""
    marker, side = kind(digit=digit), 240
    steps = ((np.arange(side) + 0.5) / side - 0.5) * 2.0 * marker.half_extent_m
    x, y = np.meshgrid(steps, -steps)  # the marker's own y is up, a picture's rows go down
    plate = marker.paint(x, y)[0].astype(np.uint8)[:, :, ::-1]
    warp = cv2.getPerspectiveTransform(np.float32([[0, 0], [side, 0], [side, side], [0, side]]), np.float32(corners))
    mask = cv2.warpPerspective(np.full((side, side), 255, np.uint8), warp, (image.shape[1], image.shape[0]))
    image[mask > 127] = cv2.warpPerspective(plate, warp, (image.shape[1], image.shape[0]))[mask > 127]
    return image


def box_of(corners):
    points = np.clip(np.asarray(corners, dtype=float), [0, 0], [WIDTH, HEIGHT])
    (x0, y0), (x1, y1) = points.min(axis=0), points.max(axis=0)
    return [float(x0), float(y0), float(x1 - x0), float(y1 - y0)]


def annotation(number, image_id, category_id, corners=None, bbox=None, **changes):
    bbox = bbox or box_of(corners)
    record = {"id": number, "image_id": image_id, "category_id": category_id, "bbox": bbox, "area": bbox[2] * bbox[3], "iscrowd": 0,
              "truncated": False, "visible_fraction": None, "digit": None, "rotation_deg": None, "corners": corners}  # fmt: skip
    return {**record, **changes}


def image_record(number, flight, **changes):
    record = {"id": number, "file_name": f"{flight}/frame_{number:06d}.jpg", "width": WIDTH, "height": HEIGHT, "flight_id": flight, "capture_ns": number * 10**9,
              "height_m": 9.0, "pose": {"position_enu_m": [0.0, 0.0, 9.0], "orientation_xyzw": [0.0, 0.0, 0.0, 1.0]}, "rectified": True, "K": list(K), "source": "real",
              "label_status": "hand_checked", "labelled_classes": ["marker", "boundary_marker", "bullseye", "green_x", "bucket"], "background": "grass", "marker_layout": "digit_right_underlined"}  # fmt: skip
    return {**record, **changes}


def master(images, annotations, flights):
    import det_schema

    return {"info": det_schema.info(), "flights": flights, "categories": det_schema.categories(), "images": images, "annotations": annotations}


def small_dataset(folder):
    """Six flights on two days, one frame each with a marker and a boundary marker: (the master's path, the frames' folder, the master)."""
    folder = Path(folder)
    images, annotations, flights = [], [], []
    for number in range(1, 7):
        flight = f"2027-03-{'06' if number <= 5 else '13'}-f{number}"
        flights.append({"id": flight, "day": flight[:10]})
        images.append(image_record(number, flight))
        numbered, boundary = square(900.0 + 90 * number, 600.0, 150.0, 20.0 * number), square(2700.0, 1500.0, 300.0)
        annotations += [annotation(2 * number, number, 1, numbered, digit=number, rotation_deg=20.0 * number), annotation(2 * number + 1, number, 2, boundary, rotation_deg=0.0)]
        frame = draw_marker(ground(number), numbered, number)
        path = folder / "masters" / images[-1]["file_name"]
        path.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(path), frame, [cv2.IMWRITE_JPEG_QUALITY, 90])
    record = master(images, annotations, flights)
    path = folder / "labels.json"
    path.write_text(json.dumps(record))
    return path, folder / "masters", record
