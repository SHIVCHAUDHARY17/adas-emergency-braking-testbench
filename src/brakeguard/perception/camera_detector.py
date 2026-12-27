"""Vehicle detection with a pretrained YOLOX-s network (Apache 2.0) in ONNX Runtime.

No training: the network already knows cars, trucks, buses and two-wheelers from COCO.
"""
from pathlib import Path

import cv2
import numpy as np

INPUT_SIZE = 640
VEHICLES = [1, 2, 3, 5, 7]  # COCO: bicycle, car, motorcycle, bus, truck
MODEL_URL = "https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_s.onnx"


def _grid() -> tuple[np.ndarray, np.ndarray]:
    """Position and size of every output cell. YOLOX uses three grids: 8, 16 and 32 pixels."""
    centres, strides = [], []
    for stride in (8, 16, 32):
        n = INPUT_SIZE // stride
        y, x = np.mgrid[0:n, 0:n]
        centres.append(np.column_stack([x.ravel(), y.ravel()]))
        strides.append(np.full((n * n, 1), stride))
    return np.vstack(centres), np.vstack(strides)


def prepare(image: np.ndarray) -> tuple[np.ndarray, float]:
    """Shrink to 640 pixels, fill the rest with grey. The network expects plain BGR values."""
    scale = min(INPUT_SIZE / image.shape[0], INPUT_SIZE / image.shape[1])
    small = cv2.resize(image, (int(image.shape[1] * scale), int(image.shape[0] * scale)))
    padded = np.full((INPUT_SIZE, INPUT_SIZE, 3), 114, dtype=np.uint8)
    padded[:small.shape[0], :small.shape[1]] = small
    return padded.transpose(2, 0, 1)[None].astype(np.float32), scale


def decode_output(raw: np.ndarray, scale: float, min_score: float) -> np.ndarray:
    """Network output (cells, 85) to boxes (N, 5): x1, y1, x2, y2, score in image pixels."""
    centres, strides = _grid()
    scores = raw[:, 4] * raw[:, 5:][:, VEHICLES].max(axis=1)
    keep = scores >= min_score
    middle = (raw[keep, :2] + centres[keep]) * strides[keep] / scale
    size = np.exp(raw[keep, 2:4]) * strides[keep] / scale
    boxes = np.hstack([middle - size / 2, size])
    chosen = cv2.dnn.NMSBoxes(boxes.tolist(), scores[keep].astype(float).tolist(), min_score, 0.5)
    chosen = np.array(chosen, dtype=int).reshape(-1)
    boxes, picked = boxes[chosen], scores[keep][chosen]
    return np.column_stack([boxes[:, :2], boxes[:, :2] + boxes[:, 2:], picked]).reshape(-1, 5)


class CameraDetector:
    def __init__(self, model: Path, min_score: float = 0.35):
        import onnxruntime

        self._session = onnxruntime.InferenceSession(str(model), providers=["CPUExecutionProvider"])
        self._input = self._session.get_inputs()[0].name
        self._min_score = min_score

    def __call__(self, image: np.ndarray) -> np.ndarray:
        tensor, scale = prepare(image)
        return decode_output(self._session.run(None, {self._input: tensor})[0][0], scale, self._min_score)
