"""Matching boxes to the labels, and what is counted from it (DAT-03, DAT-05). No ROS.

Boxes are `Detection`s of the detection contract, predictions and labels
alike, both in the pixels of one picture. A prediction finds a label of its
own class when they overlap by IoU 0.5 or more; the most confident
prediction chooses first, and a label is found once: a second box on it is a
false alarm.
"""

from __future__ import annotations

from typing import List, Optional, Sequence, Tuple

import numpy as np

from drone_mission_core.detection_contract import Detection

IOU = 0.5


def iou(a: Detection, b: Detection) -> float:
    across = min(a.cx + a.width / 2, b.cx + b.width / 2) - max(a.cx - a.width / 2, b.cx - b.width / 2)
    down = min(a.cy + a.height / 2, b.cy + b.height / 2) - max(a.cy - a.height / 2, b.cy - b.height / 2)
    shared = max(0.0, across) * max(0.0, down)
    union = a.width * a.height + b.width * b.height - shared
    return shared / union if union > 0.0 else 0.0


def match(predictions: Sequence[Detection], truths: Sequence[Detection], threshold: float = IOU) -> List[Tuple[int, Optional[int]]]:
    """(prediction, the label it found or None) for each prediction, the most confident first."""
    taken = set()
    pairs: List[Tuple[int, Optional[int]]] = []
    for number in sorted(range(len(predictions)), key=lambda index: -predictions[index].score):
        best, most = None, threshold
        for index, truth in enumerate(truths):
            if index in taken or truth.class_id != predictions[number].class_id:
                continue
            overlap = iou(predictions[number], truth)
            if overlap >= most:
                best, most = index, overlap
        if best is not None:
            taken.add(best)
        pairs.append((number, best))
    return pairs


def average_precision(predictions: Sequence[Sequence[Detection]], truths: Sequence[Sequence[Detection]], class_id: str, threshold: float = IOU) -> Optional[float]:
    """The area under precision over recall for one class, over pictures. None when there is none of the class to find."""
    wanted = sum(truth.class_id == class_id for picture in truths for truth in picture)
    if not wanted:
        return None
    scores, right = [], []
    for found, labels in zip(predictions, truths):
        mine = [item for item in found if item.class_id == class_id]
        for number, hit in match(mine, [item for item in labels if item.class_id == class_id], threshold):
            scores.append(mine[number].score)
            right.append(hit is not None)
    if not scores:
        return 0.0
    hits = np.array(right, dtype=float)[np.argsort(-np.array(scores), kind="stable")]
    recall = np.cumsum(hits) / wanted
    precision = np.cumsum(hits) / np.arange(1, len(hits) + 1)
    precision = np.maximum.accumulate(precision[::-1])[::-1]
    return float(np.sum(np.diff(np.concatenate([[0.0], recall])) * precision))


def mean_ap(predictions: Sequence[Sequence[Detection]], truths: Sequence[Sequence[Detection]], classes: Sequence[str], threshold: float = IOU) -> Optional[float]:
    """The mean over the classes there is something to find of."""
    scores = [score for score in (average_precision(predictions, truths, name, threshold) for name in classes) if score is not None]
    return float(np.mean(scores)) if scores else None
