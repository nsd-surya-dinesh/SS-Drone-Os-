"""Model adapters. No pretrained disaster model is bundled or downloaded.

The synthetic adapter exists only to validate the pipeline end-to-end. The ONNX
adapter requires an operator-supplied model and produces
``MODEL_NOT_VALIDATED`` events until a labelled evaluation exists.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from pathlib import Path

import numpy as np

from ..config import DetectorConfig
from ..models import BoundingBox, Detection


class ModelUnavailable(RuntimeError):
    pass


class DetectionAdapter(ABC):
    name: str = "abstract"

    def __init__(self, config: DetectorConfig) -> None:
        self._cfg = config

    @abstractmethod
    def detect(self, image: np.ndarray) -> list[Detection]:
        ...

    def close(self) -> None:
        return None


class SyntheticShapeDetector(DetectionAdapter):
    """Colour-blob detector for synthetic validation frames only."""

    name = "synthetic-shape"

    def detect(self, image: np.ndarray) -> list[Detection]:
        if image.ndim != 3 or image.shape[2] < 3:
            return []
        h, w = image.shape[:2]
        b, g, r = image[:, :, 0].astype(int), image[:, :, 1].astype(int), image[:, :, 2].astype(int)
        detections: list[Detection] = []
        specs = (
            ("person", (g > 150) & (r < 100) & (b < 100), 0.92, 0),
            ("visible_fire", (r > 180) & (g < 100) & (b < 100), 0.78, 1),
        )
        for class_name, mask, confidence, class_id in specs:
            ys, xs = np.nonzero(mask)
            if xs.size < 20:
                continue
            x1, x2 = float(xs.min()), float(xs.max())
            y1, y2 = float(ys.min()), float(ys.max())
            area = (x2 - x1) * (y2 - y1)
            if area < 40 or area > 0.75 * w * h:
                continue
            detections.append(
                Detection(
                    class_name=class_name,
                    confidence=confidence,
                    bbox=BoundingBox(x1=x1, y1=y1, x2=x2, y2=y2),
                    class_id=class_id,
                    attributes={"adapter": self.name, "synthetic": True},
                )
            )
            if len(detections) >= self._cfg.max_detections:
                break
        return [d for d in detections if d.confidence >= self._cfg.confidence_threshold]


class OnnxYoloDetector(DetectionAdapter):
    """Optional ONNX Runtime YOLO-family adapter.

    Requires an operator-supplied ONNX model; no weights are bundled. Output
    confidence is reported as-is and validation status stays MODEL_NOT_VALIDATED
    until a labelled evaluation dataset is recorded.
    """

    name = "onnx-yolo"

    def __init__(self, config: DetectorConfig) -> None:
        super().__init__(config)
        if not config.model_path or not Path(config.model_path).is_file():
            raise ModelUnavailable(
                "ONNX model not supplied (detector.model_path); model registry entry required"
            )
        try:
            import onnxruntime  # type: ignore
        except ImportError as exc:
            raise ModelUnavailable("onnxruntime is not installed") from exc
        self._session = onnxruntime.InferenceSession(
            config.model_path, providers=["CPUExecutionProvider"]
        )

    def detect(self, image: np.ndarray) -> list[Detection]:
        import cv2

        h, w = image.shape[:2]
        blob = cv2.dnn.blobFromImage(
            image, 1 / 255.0, (self._cfg.input_size, self._cfg.input_size), swapRB=True
        )
        outputs = self._session.run(None, {self._session.get_inputs()[0].name: blob})
        predictions = np.asarray(outputs[0]).reshape(-1)
        detections: list[Detection] = []
        # Adapter expects the common [x1,y1,x2,y2,conf,class] layout per row.
        rows = np.asarray(outputs[0])
        if rows.ndim == 2 and rows.shape[1] >= 6:
            for row in rows:
                conf = float(row[4])
                if not np.isfinite(conf) or conf < self._cfg.confidence_threshold:
                    continue
                cls = int(row[5])
                detections.append(
                    Detection(
                        class_name=self._cfg.class_names[cls]
                        if cls < len(self._cfg.class_names)
                        else f"class-{cls}",
                        confidence=conf,
                        bbox=BoundingBox(
                            x1=float(row[0]) / self._cfg.input_size * w,
                            y1=float(row[1]) / self._cfg.input_size * h,
                            x2=float(row[2]) / self._cfg.input_size * w,
                            y2=float(row[3]) / self._cfg.input_size * h,
                        ),
                        class_id=cls,
                        attributes={"adapter": self.name, "synthetic": False},
                    )
                )
                if len(detections) >= self._cfg.max_detections:
                    break
        return detections


def create_detector(config: DetectorConfig) -> DetectionAdapter:
    if config.adapter == "synthetic_shape":
        return SyntheticShapeDetector(config)
    if config.adapter == "onnx_yolo":
        return OnnxYoloDetector(config)
    raise ValueError(f"unsupported detector adapter: {config.adapter}")
