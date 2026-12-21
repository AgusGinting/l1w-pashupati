from __future__ import annotations

import numpy as np

THUMB_SIZE = (32, 24)  # width, height of the picture compared to the last inspected one


def thumbnail(img: np.ndarray) -> np.ndarray:
    """Return a small grey copy of a BGR (or grey) image, for frame_change."""
    import cv2

    grey = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
    return cv2.resize(grey, THUMB_SIZE, interpolation=cv2.INTER_AREA).astype(np.float32)


def frame_change(thumb: np.ndarray, last) -> float:
    """Return how much the picture changed: the largest grey-level change of a thumbnail cell."""
    # The largest, not the mean: a piece of trash appearing changes a few cells a lot and
    # the rest not at all. Camera noise averages out in the cells (below 3 levels).
    if last is None or last.shape != thumb.shape:
        return 255.0
    return float(np.max(np.abs(thumb - last)))
