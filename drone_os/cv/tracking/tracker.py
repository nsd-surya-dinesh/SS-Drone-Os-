"""Lightweight IoU tracker with stable track IDs and duplicate suppression."""

from __future__ import annotations

from ..models import Detection, Track
from ..config import TrackerConfig


class IoUTracker:
    def __init__(self, config: TrackerConfig) -> None:
        self._cfg = config
        self._tracks: dict[int, Track] = {}
        self._next_id = 1
        self._frame = 0

    def update(self, detections: list[Detection], frame_sequence: int) -> list[Track]:
        self._frame = frame_sequence
        for track in self._tracks.values():
            track.age += 1

        matched: set[int] = set()
        result: list[Track] = []
        for det in detections:
            best_id: int | None = None
            best_iou = 0.0
            for tid, track in self._tracks.items():
                if tid in matched or track.class_name != det.class_name:
                    continue
                score = det.bbox.iou(track.bbox)
                if score >= self._cfg.iou_threshold and score > best_iou:
                    best_iou, best_id = score, tid
            if best_id is None:
                best_id = self._next_id
                self._next_id += 1
                track = Track(
                    track_id=best_id,
                    bbox=det.bbox,
                    class_name=det.class_name,
                    confidence=det.confidence,
                    hits=1,
                    age=0,
                    last_frame=frame_sequence,
                )
                self._tracks[best_id] = track
            else:
                track = self._tracks[best_id]
                track.bbox = det.bbox
                track.confidence = det.confidence
                track.hits += 1
                track.age = 0
                track.last_frame = frame_sequence
            matched.add(best_id)
            result.append(track)

        for tid in list(self._tracks):
            track = self._tracks[tid]
            if track.age > self._cfg.max_age or (track.hits < self._cfg.min_hits and track.age > 0):
                del self._tracks[tid]
        return result

    @property
    def active_tracks(self) -> list[Track]:
        return sorted(self._tracks.values(), key=lambda t: t.track_id)
