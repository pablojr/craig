"""Unit tests for OpenCV DNN ONNX tracker decoding — no ROS required."""

import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from inmoov_perception.onnx_tracker import COCO_NAME_TO_ID, decode_yolo_onnx_output


class TestDecodeYoloOnnxOutput:
    def test_decodes_transposed_yolo11_output(self):
        # Standard YOLO11 ONNX shape: (1, 84, N)
        imgsz = 416
        raw = np.zeros((1, 84, 5), dtype=np.float32)
        person_id = COCO_NAME_TO_ID["person"]
        # Box at right-bottom quadrant: cx=312 (0.75), cy=104 (0.25), w=80, h=160
        raw[0, 0, 2] = 312.0
        raw[0, 1, 2] = 104.0
        raw[0, 2, 2] = 80.0
        raw[0, 3, 2] = 160.0
        raw[0, 4 + person_id, 2] = 0.85

        res = decode_yolo_onnx_output(raw, "person", conf_threshold=0.45, imgsz=imgsz)
        assert res is not None
        yaw, pitch, area = res
        assert abs(yaw - 0.5) < 1e-5
        assert abs(pitch - (-0.5)) < 1e-5
        assert abs(area - (80.0 * 160.0) / (416.0 * 416.0)) < 1e-5

    def test_picks_largest_box_when_multiple_match(self):
        raw = np.zeros((1, 3, 84), dtype=np.float32)
        cup_id = COCO_NAME_TO_ID["cup"]
        # Small cup at left
        raw[0, 0, :4] = [104.0, 208.0, 20.0, 20.0]
        raw[0, 0, 4 + cup_id] = 0.90
        # Larger cup at center
        raw[0, 1, :4] = [208.0, 208.0, 100.0, 100.0]
        raw[0, 1, 4 + cup_id] = 0.70

        res = decode_yolo_onnx_output(raw, "cup", conf_threshold=0.45, imgsz=416)
        assert res is not None
        yaw, pitch, _ = res
        assert abs(yaw) < 1e-5
        assert abs(pitch) < 1e-5

    def test_returns_none_below_threshold_or_unknown_class(self):
        raw = np.zeros((1, 84, 2), dtype=np.float32)
        raw[0, 4 + COCO_NAME_TO_ID["person"], 0] = 0.20
        assert decode_yolo_onnx_output(raw, "person", conf_threshold=0.45, imgsz=416) is None
        assert decode_yolo_onnx_output(raw, "unicorn", conf_threshold=0.45, imgsz=416) is None
