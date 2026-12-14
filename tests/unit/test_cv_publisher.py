import asyncio

import numpy as np

from drone_os.cv.config import CVConfig
from drone_os.cv.models import SourceType
from drone_os.cv.publisher import CVPublisher
from drone_os.cv.communication.client import EventClient


class FakeClient:
    def __init__(self, fail=False):
        self.events = []
        self.frames = []
        self.health = []
        self.started = False
        self.stopped = False
        self.fail = fail

    def start(self):
        self.started = True

    async def stop(self):
        self.stopped = True

    def enqueue_event(self, event):
        if self.fail:
            return False
        self.events.append(event)
        return True

    def enqueue_frame(self, data, camera_id, frame_reference, annotated):
        if not self.fail:
            self.frames.append((data, camera_id, frame_reference, annotated))
        return not self.fail

    def enqueue_health(self, health):
        if not self.fail:
            self.health.append(health)
        return not self.fail

    @property
    def queue_metrics(self):
        return {"queued": 0}


class FakeDetector:
    def detect(self, image):
        from drone_os.cv.models import BoundingBox, Detection

        return [
            Detection(
                class_name="person",
                confidence=0.9,
                bbox=BoundingBox(x1=0, y1=0, x2=20, y2=20),
            )
        ]


class FakeSource:
    source_type = SourceType.PHYSICAL_CAMERA
    detail = "fake physical camera"

    def __init__(self, frames=2):
        self._frames = frames
        self.closed = False
        self._clock = None

    def set_clock(self, clock):
        self._clock = clock

    def ok(self):
        return not self.closed

    @property
    def detail(self):
        return "fake physical camera"

    def frames(self):
        for i in range(self._frames):
            yield np.zeros((48, 64, 3), dtype=np.uint8)

    def envelope(self, frame, source_frame_id):
        from drone_os.cv.models import FrameEnvelope

        return FrameEnvelope(
            frame=frame,
            source_type=SourceType.PHYSICAL_CAMERA,
            camera_id="fake-cam",
            vehicle_id="fake-vehicle",
            sequence=source_frame_id + 1,
            capture_timestamp=1.0 + source_frame_id,
            source_frame_id=source_frame_id,
        )

    def close(self):
        self.closed = True


def make_publisher(client=None, frames=2):
    cfg = CVConfig()
    cfg.camera.source = "laptop_webcam"
    cfg.camera.source_type = "PHYSICAL_CAMERA"
    cfg.camera.width = 64
    cfg.camera.height = 48
    cfg.camera.fps = 1000
    cfg.camera.frame_skip = 0
    cfg.events.persistence_frames = 1
    client = client or FakeClient()
    source = FakeSource(frames)
    from drone_os.cv.event_manager.manager import EventManager
    from drone_os.core.models import GeoPoint

    manager = EventManager(cfg.events, GeoPoint(lat=0, lon=0))
    runner = __import__("drone_os.cv.inference.runner", fromlist=["CVRunner"]).CVRunner(
        cfg, manager, source=source, detector=FakeDetector()
    )
    return CVPublisher(cfg, client=client, event_manager=manager, runner=runner,
                       health_every=1), source, client


def test_publisher_config_loads_webcam():
    pub = CVPublisher.from_config("configs/cv_laptop_webcam.yaml")
    assert pub.diagnostics()["source"] == "laptop_webcam"
    assert pub.diagnostics()["source_type"] == "PHYSICAL_CAMERA"


def test_publisher_processes_and_publishes():
    pub, source, client = make_publisher()
    summary = asyncio.run(pub.run(max_frames=2))
    assert client.started and client.stopped
    assert source.closed
    assert summary["frames_published"] == 2
    assert summary["events_published"] >= 1
    assert summary["health_published"] == 2
    assert all(e.source_type is SourceType.PHYSICAL_CAMERA for e in client.events)
    assert all(e.location is None for e in client.events)
    assert all(frame[2] > 0 for frame in client.frames)


def test_publisher_network_unavailable_does_not_crash():
    pub, source, client = make_publisher(client=FakeClient(fail=True))
    summary = asyncio.run(pub.run(max_frames=1))
    assert summary["frames_published"] == 0
    assert summary["events_published"] == 0
    assert source.closed and client.stopped


def test_publisher_webcam_init_failure_emits_failure_event():
    from drone_os.cv.inference.runner import CVRunner
    from drone_os.cv.event_manager.manager import EventManager
    from drone_os.core.models import GeoPoint

    cfg = CVConfig()
    manager = EventManager(cfg.events, GeoPoint(lat=0, lon=0))
    client = FakeClient()

    class BrokenRunner:
        def start(self):
            raise RuntimeError("cannot open webcam")

        def stop(self):
            pass

        _source = None

    pub = CVPublisher(cfg, client=client, event_manager=manager, runner=BrokenRunner())
    try:
        asyncio.run(pub.run())
        raise AssertionError("startup failure not propagated")
    except RuntimeError as exc:
        assert "cannot open webcam" in str(exc)
    assert client.events and client.events[0].event_type.value == "CAMERA_FAILURE"
    assert client.stopped


def test_publisher_has_no_flight_control_dependency():
    source = open("drone_os/cv/publisher.py", encoding="utf-8").read()
    lines = [line.strip() for line in source.splitlines()]
    for line in lines:
        if line.startswith(("from ", "import ")):
            assert "hal" not in line.lower(), line
    for forbidden in ("send_command(", "send_setpoint(", "arm_all(", "takeoff(", "rtl("):
        assert forbidden not in source.lower()

