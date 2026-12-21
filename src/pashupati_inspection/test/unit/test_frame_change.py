"""How much the picture changed between two frames (interval mode skips still scenes)."""

from __future__ import annotations

import numpy as np
from pashupati_inspection.core.frame_change import frame_change, thumbnail
import pytest

from dharma_utils.math import default_rng


def test_change_between_frames():
    """A still scene is no change; something new in a corner is."""
    pytest.importorskip('cv2')
    floor = np.full((480, 640, 3), 120, np.uint8)
    noisy = np.clip(floor + default_rng(1).normal(0, 4, floor.shape), 0, 255)
    trash = floor.copy()
    trash[400:440, 600:640] = 20  # 40 x 40 px near a corner
    assert frame_change(thumbnail(noisy.astype(np.uint8)), thumbnail(floor)) < 3.0
    assert frame_change(thumbnail(trash), thumbnail(floor)) > 30.0
    assert frame_change(thumbnail(floor), None) == 255.0
