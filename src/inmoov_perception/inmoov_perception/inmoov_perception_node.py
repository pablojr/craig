"""InMoov perception node.

- Subscribes to the webcam image (`/camera/image_raw`).
- Optionally runs CPU-only YOLO ONNX tracking via OpenCV DNN (`cv2.dnn`) and
  publishes normalized target coordinates on `/inmoov/head_target`.
- Subscribes to `/inmoov/vision_query` (plain text or JSON `{call_id, question}`).
- Sends the latest frame to Ollama (`qwen3-vl:8b-instruct` by default) using stdlib
  HTTP and publishes the answer on `/inmoov/vision_result`.
"""

import base64
import json
import os
import threading
import urllib.error
import urllib.request

import cv2
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .onnx_tracker import OnnxYoloTracker


def decode_query_message(raw: str) -> tuple[str | None, str]:
    """Decode a `/inmoov/vision_query` payload.

    Accepts either a plain text question or a JSON object with `question` and
    optional `call_id`.
    """
    text = (raw or "").strip()
    if text.startswith("{"):
        try:
            payload = json.loads(text)
            if isinstance(payload, dict):
                call_id = payload.get("call_id")
                question = str(payload.get("question", "")).strip()
                return (str(call_id) if call_id else None, question)
        except (json.JSONDecodeError, TypeError):
            pass
    return (None, text)


def encode_result_message(answer: str, call_id: str | None = None) -> str:
    """Encode a `/inmoov/vision_result` payload."""
    if call_id:
        return json.dumps({"call_id": call_id, "result": answer})
    return answer


class InMoovPerceptionNode(Node):
    def __init__(self):
        super().__init__("inmoov_perception_node")

        # Parameters
        self.declare_parameter("ollama_url", "http://10.0.0.202:11434/v1/chat/completions")
        self.declare_parameter("vlm_model", "qwen3-vl:8b-instruct")
        self.declare_parameter("target_class", "person")
        self.declare_parameter("yolo_onnx_path", "")
        self.declare_parameter("yolo_imgsz", 416)
        self.declare_parameter("yolo_confidence", 0.45)
        self.declare_parameter("tracking_rate_hz", 16.0)
        self.declare_parameter("vlm_timeout_s", 15.0)
        self.declare_parameter("vlm_max_tokens", 80)

        self.ollama_url = self.get_parameter("ollama_url").get_parameter_value().string_value
        self.vlm_model = self.get_parameter("vlm_model").get_parameter_value().string_value
        self.target_class = self.get_parameter("target_class").get_parameter_value().string_value.strip().lower()
        onnx_path = self.get_parameter("yolo_onnx_path").get_parameter_value().string_value.strip()
        yolo_imgsz = self.get_parameter("yolo_imgsz").get_parameter_value().integer_value
        yolo_confidence = self.get_parameter("yolo_confidence").get_parameter_value().double_value
        tracking_rate_hz = max(1.0, self.get_parameter("tracking_rate_hz").get_parameter_value().double_value)
        self.vlm_timeout_s = self.get_parameter("vlm_timeout_s").get_parameter_value().double_value
        self.vlm_max_tokens = self.get_parameter("vlm_max_tokens").get_parameter_value().integer_value

        self.bridge = CvBridge()
        self.latest_bgr = None
        self.frame_lock = threading.Lock()

        # Optional OpenCV DNN ONNX tracker (zero PyTorch/CUDA dependency)
        self.tracker = None
        if onnx_path and os.path.isfile(onnx_path):
            self.tracker = OnnxYoloTracker(
                onnx_path=onnx_path,
                imgsz=yolo_imgsz,
                conf_threshold=yolo_confidence,
            )
            self.get_logger().info(f"Loaded OpenCV DNN ONNX tracker: {onnx_path}")
        else:
            self.get_logger().warning(
                "Head tracking disabled (set `yolo_onnx_path` to a valid .onnx file to enable). "
                "VLM /inmoov/vision_query remains active."
            )

        # Subscriptions (keep only newest frame, best-effort, to avoid lag)
        camera_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(Image, "/camera/image_raw", self.image_cb, camera_qos)
        self.create_subscription(String, "/inmoov/vision_query", self.query_cb, 10)
        self.create_subscription(String, "/inmoov/track_class", self.track_class_cb, 10)

        # Publishers
        self.target_pub = self.create_publisher(Point, "/inmoov/head_target", 10)
        self.result_pub = self.create_publisher(String, "/inmoov/vision_result", 10)

        if self.tracker is not None:
            self.create_timer(1.0 / tracking_rate_hz, self.tracking_loop)

        self.get_logger().info(
            f"Perception ready: model={self.vlm_model}, ollama_url={self.ollama_url}, "
            f"target_class={self.target_class}"
        )

    # ------------------------------------------------------------------ #
    # Callbacks
    # ------------------------------------------------------------------ #
    def image_cb(self, msg: Image):
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        with self.frame_lock:
            self.latest_bgr = bgr

    def track_class_cb(self, msg: String):
        new_class = msg.data.strip().lower()
        if new_class:
            self.target_class = new_class
            self.get_logger().info(f"Tracking target switched to: {self.target_class}")

    def query_cb(self, msg: String):
        call_id, question = decode_query_message(msg.data)
        threading.Thread(
            target=self._run_vlm, args=(question, call_id), daemon=True
        ).start()

    # ------------------------------------------------------------------ #
    # Tracking loop (OpenCV DNN ONNX)
    # ------------------------------------------------------------------ #
    def tracking_loop(self):
        if self.tracker is None:
            return
        with self.frame_lock:
            if self.latest_bgr is None:
                return
            frame = self.latest_bgr.copy()

        detection = self.tracker.detect_target(frame, self.target_class)
        if detection is not None:
            pt = Point()
            pt.x, pt.y, pt.z = detection
            self.target_pub.publish(pt)

    # ------------------------------------------------------------------ #
    # VLM query handling (stdlib HTTP)
    # ------------------------------------------------------------------ #
    def _run_vlm(self, prompt: str, call_id: str | None = None):
        if not prompt:
            self._publish_result("Please ask a visual question.", call_id)
            return

        with self.frame_lock:
            if self.latest_bgr is None:
                self._publish_result("My camera feed is currently offline.", call_id)
                return
            frame = cv2.resize(self.latest_bgr, (640, 480))

        _, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
        b64_img = base64.b64encode(buf).decode("utf-8")

        payload = {
            "model": self.vlm_model,
            "messages": [
                {
                    "role": "user",
                    "content": [
                        {
                            "type": "text",
                            "text": f"Answer concisely in one natural spoken sentence: {prompt}",
                        },
                        {
                            "type": "image_url",
                            "image_url": {"url": f"data:image/jpeg;base64,{b64_img}"},
                        },
                    ],
                }
            ],
            "stream": False,
            "max_tokens": self.vlm_max_tokens,
            "temperature": 0.2,
        }
        try:
            req = urllib.request.Request(
                self.ollama_url,
                data=json.dumps(payload).encode("utf-8"),
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=self.vlm_timeout_s) as resp:
                data = json.loads(resp.read().decode("utf-8"))
            msg = data["choices"][0]["message"]
            answer = (msg.get("content") or "").strip()
            if not answer:
                answer = "I could not generate a response."
        except Exception as e:
            self.get_logger().error(f"Ollama VLM error: {e}")
            answer = "I had trouble processing what I see."
        self._publish_result(answer, call_id)

    def _publish_result(self, text: str, call_id: str | None = None):
        msg = String()
        msg.data = encode_result_message(text, call_id)
        self.result_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = InMoovPerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
