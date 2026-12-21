"""The inspection worker loop (no ROS): back to back or every interval_sec, newest frame only."""

# It keeps the model loaded while inspecting and frees it once inspection is off.
# No backlog: a frame the model had no time for is replaced by a newer one, never queued.

from __future__ import annotations

from dataclasses import dataclass
import threading
import time

from pashupati_inspection.core.engine import PERIODIC, InspectionEngine
from pashupati_inspection.core.frame_change import frame_change, thumbnail
from pashupati_inspection.core.images import fit_width, jpeg

EVIDENCE_QUALITY = 90
MODEL_QUALITY = 85


@dataclass(frozen=True)
class Frame:
    """A camera frame: BGR image, camera stamp, frame id, when it was taken (time.time)."""

    image: object
    sec: int
    nanosec: int
    frame_id: str
    taken_at: float


class InspectionLoop:
    """The worker thread's loop; the node gives it the latest frame and publishes verdicts."""

    def __init__(self, engine: InspectionEngine, latest, on_verdict, log):
        self.engine = engine
        self.latest = latest  # () -> Frame | None, fresh frames only
        self.on_verdict = on_verdict  # (verdict, frame, evidence jpeg) after a report
        self.log = log  # (level, message)
        self.stop = threading.Event()
        self.wake = threading.Event()  # a live parameter changed: re-check at once
        self.next_capture = 0.0
        self.last_thumb = None
        self.unchanged = 0  # frames skipped: the picture was the same as the last one
        self.due: Frame | None = None  # interval mode: the one frame waiting, newest wins

    def pause(self, seconds: float):
        """Wait, but wake up at once when a live parameter changes or the node stops."""
        self.wake.wait(seconds)
        self.wake.clear()

    def inspect(self, source: str, wait: float, frame: Frame | None = None):
        """Inspect the given or else the latest frame; return (verdict or None, message)."""
        if frame is None:
            frame = self.latest()
            if frame is None:
                self.engine.set_state('error', 'no recent camera frame')
                return None, 'no recent camera frame'
        image = fit_width(frame.image, self.engine.config.max_image_width)
        verdict, message = self.engine.inspect(
            jpeg(image, MODEL_QUALITY), source, frame.taken_at, wait
        )
        if verdict is not None and verdict.report:
            self.on_verdict(verdict, frame, jpeg(frame.image, EVIDENCE_QUALITY))
        return verdict, message

    def capture(self) -> bool:
        """Interval mode: hand the latest frame over every interval_sec unless nothing changed."""
        config = self.engine.config
        now = time.monotonic()
        if not config.enabled or config.interval_sec <= 0.0 or now < self.next_capture:
            return False
        frame = self.latest()
        if frame is None:
            return False
        self.next_capture = now + config.interval_sec
        thumb = thumbnail(frame.image)
        if config.queue_min_change > 0.0 and (
            frame_change(thumb, self.last_thumb) < config.queue_min_change
        ):
            self.unchanged += 1  # standing still: the same floor again
            return False
        self.last_thumb = thumb
        self.due = frame  # replaces one the model had no time for
        self.wake.set()
        return True

    def step(self):
        """One round of the worker loop."""
        engine, config = self.engine, self.engine.config
        if not config.enabled:
            if engine.unload():  # off frees the model's memory; on loads it again
                self.log('info', 'model unloaded, inspection off')
            engine.set_state('off')
            self.pause(5.0)
        elif engine.loaded != config.model:
            if not engine.load(config.model) and not self.stop.is_set():
                if engine.state == 'error':
                    self.log('warning', engine.error)
                self.pause(10.0)  # retry, or load another model as soon as one is chosen
        elif self.due is not None:  # interval mode
            frame, self.due = self.due, None
            verdict, message = self.inspect(PERIODIC, 0.5, frame)
            if verdict is None and not self.stop.is_set():
                self.log('warning', message)  # dropped: the next interval brings a newer frame
            self.pause(0.05)
        elif config.interval_sec != 0.0:  # capture() hands frames over; < 0: stop points only
            engine.set_state('running')
            self.pause(5.0)
        else:
            verdict, message = self.inspect(PERIODIC, wait=0.5)
            if verdict is None and not self.stop.is_set():
                self.log('warning', message)
                self.pause(1.0)
            self.pause(0.05)  # room for a stop point's check between periodic ones

    def run(self):
        """Loop until stop is set."""
        while not self.stop.is_set():
            self.step()
