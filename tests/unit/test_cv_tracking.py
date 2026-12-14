from drone_os.cv.config import TrackerConfig
from drone_os.cv.models import BoundingBox, Detection, Track
from drone_os.cv.tracking.tracker import IoUTracker


def test_track_ids_are_stable_for_moving_detection():
    tracker = IoUTracker(TrackerConfig(iou_threshold=0.2, max_age=3, min_hits=1))
    first = tracker.update(
        [Detection("person", 0.9, BoundingBox(x1=0, y1=0, x2=10, y2=10))], 1
    )
    second = tracker.update(
        [Detection("person", 0.9, BoundingBox(x1=1, y1=0, x2=11, y2=10))], 2
    )
    assert first[0].track_id == second[0].track_id
    assert second[0].hits == 2


def test_disjoint_detections_get_distinct_tracks():
    tracker = IoUTracker(TrackerConfig(iou_threshold=0.3, max_age=3, min_hits=1))
    tracks = tracker.update(
        [
            Detection("person", 0.9, BoundingBox(x1=0, y1=0, x2=10, y2=10)),
            Detection("person", 0.8, BoundingBox(x1=50, y1=50, x2=60, y2=60)),
        ],
        1,
    )
    assert len({t.track_id for t in tracks}) == 2


def test_stale_tracks_expire():
    tracker = IoUTracker(TrackerConfig(iou_threshold=0.3, max_age=2, min_hits=1))
    tracker.update([Detection("person", 0.9, BoundingBox(x1=0, y1=0, x2=10, y2=10))], 1)
    for frame in range(2, 6):
        assert tracker.update([], frame) == []
    assert tracker.active_tracks == []
