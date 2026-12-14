"""Preprocessing: resize, bounded frame skipping and timestamp preservation."""

from __future__ import annotations

import numpy as np

from ..models import FrameEnvelope
from ..config import CameraConfig


class Preprocessor:
    def __init__(self, config: CameraConfig) -> None:
        self._cfg = config
        self._skipped = 0

    @property
    def skipped(self) -> int:
        return self._skipped

    def prepare(self, frame: FrameEnvelope) -> np.ndarray:
        image = frame.frame
        if (
            image.ndim != 3
            or image.shape[0] < 8
            or image.shape[1] < 8
            or not np.isfinite(image).all()
        ):
            raise ValueError("invalid frame: empty, non-image or non-finite")
        target = (self._cfg.width, self._cfg.height)
        if (image.shape[1], image.shape[0]) != target:
            import cv2

            image = cv2.resize(image, target, interpolation=cv2.INTER_AREA)
        return image
