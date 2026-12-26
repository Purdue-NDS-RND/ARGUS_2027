"""Which flight trains, validates and tests (DAT-01), and the pictures that would leak between them. No ROS.

A split is made of whole flights, never of frames: neighbouring frames of
one flight are the same picture a metre on. Whole field days are held out
for the test; of the other days' flights about 15% validate, chosen by a
hash of their names and the seed, so the choice does not depend on the
order they are listed in. Pictures of two splits whose perceptual hashes
are 6 bits or less apart are near copies, and the build fails on them.
"""

from __future__ import annotations

import hashlib
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

import numpy as np

SPLITS = ("train", "val", "test")
VAL_SHARE = 0.15
MAX_NEAR_BITS = 6


class SplitError(ValueError):
    """The flights cannot be split as asked. The message says why."""


def assign(flights: Sequence[Mapping[str, Any]], test_days: Sequence[str], val_flights: Optional[Sequence[str]] = None, seed: int = 0, val_share: float = VAL_SHARE) -> Dict[str, str]:
    """{flight id: train, val or test}."""
    days = {str(flight["day"]) for flight in flights}
    unknown = sorted(set(map(str, test_days)) - days)
    if unknown:
        raise SplitError(f"no flight was flown on test day {', '.join(unknown)}: the days are {', '.join(sorted(days))}")
    held_out = {flight["id"] for flight in flights if str(flight["day"]) in set(map(str, test_days))}
    rest = [flight["id"] for flight in flights if flight["id"] not in held_out]
    if len(rest) < 2:
        raise SplitError(f"{len(rest)} flight(s) are left to train and validate on: a split is by flight, so it takes two flights at least")
    if val_flights is None:
        ranked = sorted(rest, key=lambda flight: hashlib.sha256(f"{seed}:{flight}".encode()).hexdigest())
        chosen = set(ranked[: max(1, int(round(val_share * len(rest))))])
    else:
        chosen = set(val_flights)
        wrong = sorted(chosen - set(rest))
        if wrong or not chosen or len(chosen) == len(rest):
            raise SplitError(f"the validation flights must be some of the training days' flights, not all; {', '.join(wrong) or 'as given they are not'}")
    return {**{flight: "val" if flight in chosen else "train" for flight in rest}, **{flight: "test" for flight in held_out}}


def phash(image: np.ndarray) -> int:
    """A 64-bit perceptual hash: the signs of the picture's lowest cosine terms about their median."""
    import cv2

    grey = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
    terms = cv2.dct(cv2.resize(grey, (32, 32), interpolation=cv2.INTER_AREA).astype(np.float32))[:8, :8].flatten()
    bits = terms > np.median(terms[1:])  # the first term is the brightness
    return int(sum(1 << index for index, bit in enumerate(bits) if bit))


def distance(first: int, second: int) -> int:
    return bin(int(first) ^ int(second)).count("1")


def near_duplicates(hashes: Mapping[str, int], split_of: Mapping[str, str], max_bits: int = MAX_NEAR_BITS) -> List[Tuple[str, str, int]]:
    """(name, name, bits apart) for each pair in two different splits within `max_bits`."""
    names = sorted(hashes)
    if not names:
        return []
    bits = np.unpackbits(np.array([[(int(hashes[name]) >> (8 * byte)) & 0xFF for byte in range(8)] for name in names], dtype=np.uint8), axis=1).astype(np.int16)
    splits = np.array([split_of[name] for name in names])
    found = []
    for index in range(len(names) - 1):
        apart = np.abs(bits[index + 1 :] - bits[index]).sum(axis=1)
        for other in np.flatnonzero((apart <= max_bits) & (splits[index + 1 :] != splits[index])):
            found.append((names[index], names[index + 1 + int(other)], int(apart[other])))
    return found
