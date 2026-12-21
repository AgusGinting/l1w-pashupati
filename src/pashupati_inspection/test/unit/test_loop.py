from __future__ import annotations

from dataclasses import replace
import time

from fakes import FakeOllama
import numpy as np
from pashupati_inspection.core.config import AnomalyConfig
from pashupati_inspection.core.engine import STOP_POINT, InspectionEngine
from pashupati_inspection.core.loop import Frame, InspectionLoop
import pytest

from dharma_utils.config import build

pytest.importorskip('cv2')


class Camera:
    """The latest frame the node would hand the loop."""

    def __init__(self):
        self.frame = None

    def show(self, grey: int):
        image = np.full((48, 64, 3), grey, np.uint8)
        self.frame = Frame(image, 1, 2, 'camera', time.time())


def make(tmp_path, **values):
    fake = FakeOllama()
    engine = InspectionEngine(build(AnomalyConfig, values), fake)
    camera, verdicts, logs = Camera(), [], []
    loop = InspectionLoop(
        engine,
        lambda: camera.frame,
        lambda v, f, data: verdicts.append((v, f, data)),
        lambda level, message: logs.append((level, message)),
    )
    return loop, camera, fake, verdicts


def test_a_stop_point_inspection_reports_with_the_frame(tmp_path):
    loop, camera, fake, verdicts = make(tmp_path, interval_sec=-1.0)
    loop.step()  # loads the model
    assert loop.engine.state == 'running' and fake.loads == ['qwen3-vl:2b-instruct']
    assert loop.inspect(STOP_POINT, 0.1) == (None, 'no recent camera frame')
    camera.show(128)
    verdict, message = loop.inspect(STOP_POINT, 0.1)
    assert verdict.report and message.startswith('trash')
    (_, frame, data), = verdicts  # fmt: skip
    assert frame.sec == 1 and data[:2] == b'\xff\xd8'  # the evidence JPEG


def test_interval_inspects_only_the_newest_frame_and_skips_still_scenes(tmp_path):
    loop, camera, fake, verdicts = make(tmp_path, interval_sec=1.0)
    loop.step()  # load
    for grey in (40, 120, 200, 200):  # the model was busy: no backlog builds up
        camera.show(grey)
        loop.next_capture = 0.0
        loop.capture()
    assert loop.unchanged == 1
    loop.step()
    loop.step()  # nothing left: waits for the next interval
    assert len(fake.asked) == 1 and loop.due is None
    assert verdicts[0][1].image[0, 0, 0] == 200  # the newest picture, not the first


def test_switched_off_the_model_is_freed(tmp_path):
    loop, _, fake, _ = make(tmp_path, interval_sec=-1.0)
    loop.step()
    loop.engine.config = replace(loop.engine.config, enabled=False)
    loop.wake.set()
    loop.step()
    assert fake.unloads == ['qwen3-vl:2b-instruct'] and loop.engine.state == 'off'

