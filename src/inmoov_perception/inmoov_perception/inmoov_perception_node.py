"""InMoov perception node.

- Subscribes to the webcam image (`/camera/image_raw`).
- Runs YOLO11n on CPU to track a target class.
- Publishes a normalized target pose on `/inmoov/head_target` (geometry_msgs/Point).
- Subscribes to `/inmoov/vision_query` (plain text or JSON `{call_id, question}`).
- Sends the latest frame to Ollama (`qwen3-vl:8b-instruct` by default) and publishes
  the answer on `/inmoov/vision_result` (preserving `call_id` if provided).
"""

import base64
import json
import threading
import cv2
import requests
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from geometry_msgs.msg import Point
from cv_bridge import CvBridge
from ultralytics import YOLO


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
    """Encode a `/inmoov/vision_result` payload.

    Returns JSON `{"call_id": ..., "result": ...}` when `call_id` is set,
    otherwise returns plain text for manual/CLI consumers.
    """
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
        self.declare_parameter("yolo_model", "yolo11n.pt")
        self.declare_parameter("yolo_imgsz", 416)
        self.declare_parameter("yolo_confidence", 0.45)
        self.declare_parameter("tracking_rate_hz", 16.0)
        self.declare_parameter("vlm_timeout_s", 15.0)
        self.declare_parameter("vlm_max_tokens", 80)

        self.ollama_url = self.get_parameter("ollama_url").get_parameter_value().string_value
        self.vlm_model = self.get_parameter("vlm_model").get_parameter_value().string_value
        self.target_class = self.get_parameter("target_class").get_parameter_value().string_value.strip().lower()
        yolo_model = self.get_parameter("yolo_model").get_parameter_value().string_value
        self.yolo_imgsz = self.get_parameter("yolo_imgsz").get_parameter_value().integer_value
        self.yolo_confidence = self.get_parameter("yolo_confidence").get_parameter_value().double_value
        tracking_rate_hz = max(1.0, self.get_parameter("tracking_rate_hz").get_parameter_value().double_value)
        self.vlm_timeout_s = self.get_parameter("vlm_timeout_s").get_parameter_value().double_value
        self.vlm_max_tokens = self.get_parameter("vlm_max_tokens").get_parameter_value().integer_value

        self.bridge = CvBridge()
        self.latest_bgr = None
        self.frame_lock = threading.Lock()

        # Load YOLO model (CPU)
        self.detector = YOLO(yolo_model)

        # Subscriptions
        self.create_subscription(Image, "/camera/image_raw", self.image_cb, 10)
        self.create_subscription(String, "/inmoov/vision_query", self.query_cb, 10)
        self.create_subscription(String, "/inmoov/track_class", self.track_class_cb, 10)

        # Publishers
        self.target_pub = self.create_publisher(Point, "/inmoov/head_target", 10)
        self.result_pub = self.create_publisher(String, "/inmoov/vision_result", 10)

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
    # Tracking loop
    # ------------------------------------------------------------------ #
    def tracking_loop(self):
        with self.frame_lock:
            if self.latest_bgr is None:
                return
            frame = self.latest_bgr.copy()

        h, w, _ = frame.shape
        results = self.detector.predict(
            frame, imgsz=self.yolo_imgsz, device="cpu", verbose=False
        )

        best_box = None
        best_area = 0.0
        for r in results:
            for box in r.boxes:
                cls_name = self.detector.names[int(box.cls)].lower()
                conf = float(box.conf)
                if cls_name == self.target_class and conf > self.yolo_confidence:
                    x1, y1, x2, y2 = box.xyxy[0].tolist()
                    area = (x2 - x1) * (y2 - y1)
                    if area > best_area:
                        best_area = area
                        best_box = (x1, y1, x2, y2)

        if best_box is not None:
            x1, y1, x2, y2 = best_box
            cx = ((x1 + x2) / 2.0) / w
            cy = ((y1 + y2) / 2.0) / h
            pt = Point()
            pt.x = (cx - 0.5) * 2.0     # Normalized yaw [-1, 1]
            pt.y = (cy - 0.5) * 2.0     # Normalized pitch [-1, 1]
            pt.z = best_area / (w * h)  # Normalized area (proximity)
            self.target_pub.publish(pt)

    # ------------------------------------------------------------------ #
    # VLM query handling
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
            r = requests.post(self.ollama_url, json=payload, timeout=self.vlm_timeout_s)
            r.raise_for_status()
            msg = r.json()["choices"][0]["message"]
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
