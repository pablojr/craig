"""Lightweight OpenCV DNN YOLO-ONNX tracker (no PyTorch or Ultralytics required)."""

import cv2
import numpy as np

# Standard 80 COCO classes in YOLOv8 / YOLO11 order
COCO_CLASSES: tuple[str, ...] = (
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck",
    "boat", "traffic light", "fire hydrant", "stop sign", "parking meter", "bench",
    "bird", "cat", "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra",
    "giraffe", "backpack", "umbrella", "handbag", "tie", "suitcase", "frisbee",
    "skis", "snowboard", "sports ball", "kite", "baseball bat", "baseball glove",
    "skateboard", "surfboard", "tennis racket", "bottle", "wine glass", "cup",
    "fork", "knife", "spoon", "bowl", "banana", "apple", "sandwich", "orange",
    "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch",
    "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse",
    "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink",
    "refrigerator", "book", "clock", "vase", "scissors", "teddy bear",
    "hair drier", "toothbrush",
)

COCO_NAME_TO_ID: dict[str, int] = {name: idx for idx, name in enumerate(COCO_CLASSES)}


def decode_yolo_onnx_output(
    raw_output: np.ndarray,
    target_class: str,
    conf_threshold: float,
    imgsz: int,
) -> tuple[float, float, float] | None:
    """Decode a YOLO ONNX output tensor and return `(norm_x, norm_y, norm_area)`
    for the largest detection of `target_class` above `conf_threshold`.

    Returns `None` if `target_class` is unknown or no detection passes.
    """
    class_id = COCO_NAME_TO_ID.get(target_class.strip().lower())
    if class_id is None:
        return None

    preds = np.asarray(raw_output)
    if preds.ndim == 3:
        preds = preds[0]
    if preds.ndim != 2:
        return None

    expected_cols = 4 + len(COCO_CLASSES)
    if preds.shape[0] == expected_cols and preds.shape[1] != expected_cols:
        preds = preds.T
    if preds.shape[1] < expected_cols:
        return None

    scores = preds[:, 4 + class_id]
    mask = scores > conf_threshold
    if not np.any(mask):
        return None

    filtered = preds[mask]
    # Pick the largest bounding box among confident matches
    areas = filtered[:, 2] * filtered[:, 3]
    best = filtered[int(np.argmax(areas))]

    cx, cy, bw, bh = float(best[0]), float(best[1]), float(best[2]), float(best[3])
    # YOLO ONNX exports are in [0, imgsz] pixel coordinates
    norm_cx = cx / float(imgsz)
    norm_cy = cy / float(imgsz)
    norm_area = (bw * bh) / float(imgsz * imgsz)

    yaw = max(-1.0, min(1.0, (norm_cx - 0.5) * 2.0))
    pitch = max(-1.0, min(1.0, (norm_cy - 0.5) * 2.0))
    return (yaw, pitch, max(0.0, min(1.0, norm_area)))


class OnnxYoloTracker:
    """CPU-only YOLO ONNX detector backed by `cv2.dnn`."""

    def __init__(self, onnx_path: str, imgsz: int = 416, conf_threshold: float = 0.45):
        self.imgsz = int(imgsz)
        self.conf_threshold = float(conf_threshold)
        self.net = cv2.dnn.readNetFromONNX(onnx_path)
        self.net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
        self.net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)

    def detect_target(self, bgr_frame: np.ndarray, target_class: str) -> tuple[float, float, float] | None:
        blob = cv2.dnn.blobFromImage(
            bgr_frame,
            scalefactor=1.0 / 255.0,
            size=(self.imgsz, self.imgsz),
            swapRB=True,
            crop=False,
        )
        self.net.setInput(blob)
        output = self.net.forward()
        return decode_yolo_onnx_output(output, target_class, self.conf_threshold, self.imgsz)
