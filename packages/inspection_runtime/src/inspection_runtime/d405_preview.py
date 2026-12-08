"""Latest-frame HTTP previews from the existing D405 ROS driver."""
import threading
import time
from urllib.parse import urlsplit

import cv2
import numpy as np
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image

TOPICS = {"color": "/d405/camera/color/image_raw", "depth": "/d405/camera/depth/image_rect_raw"}
STALE_SECONDS = 3.0


def encode_preview(name, msg):
    if name == "color" and msg.encoding.lower() in ("rgb8", "bgr8"):
        frame = np.ndarray((msg.height, msg.width, 3), np.uint8,
                           buffer=msg.data, strides=(msg.step, 3, 1))
        if msg.encoding.lower() == "rgb8":
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
    elif name == "depth" and msg.encoding.lower() == "16uc1":
        raw = np.ndarray((msg.height, msg.width), ">u2" if msg.is_bigendian else "<u2",
                         buffer=msg.data, strides=(msg.step, 2))
        gray = 255 - np.clip((raw.astype(np.float32) - 150) * (255 / 1850), 0, 255).astype(np.uint8)
        frame = cv2.applyColorMap(gray, cv2.COLORMAP_TURBO)
        frame[raw == 0] = 0
    else:
        raise ValueError(f"unexpected {name} encoding {msg.encoding}")
    ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 65])
    if not ok:
        raise ValueError("JPEG encoding failed")
    return jpeg.tobytes()


class D405Preview:
    def __init__(self):
        self.condition = threading.Condition()
        self.clients = dict.fromkeys(TOPICS, 0)
        self.latest = {}
        self.stopped = False
        self.context = Context()
        rclpy.init(args=[], context=self.context, signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node("d405_web_preview", context=self.context,
                                      enable_rosout=False, start_parameter_services=False)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.subscriptions = {}
        self.qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.node.create_timer(.25, self.update_subscriptions)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        waiting = np.full((360, 640, 3), 30, np.uint8)
        cv2.putText(waiting, "Waiting for D405 frames", (105, 190),
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (205, 205, 205), 2, cv2.LINE_AA)
        self.waiting = cv2.imencode(".jpg", waiting)[1].tobytes()

    def update_subscriptions(self):
        with self.condition:
            for name, topic in TOPICS.items():
                if self.clients[name] and name not in self.subscriptions:
                    self.subscriptions[name] = self.node.create_subscription(
                        Image, topic, lambda msg, key=name: self.receive(key, msg), self.qos)
                elif not self.clients[name] and name in self.subscriptions:
                    self.node.destroy_subscription(self.subscriptions.pop(name))
                    self.latest.pop(name, None)

    def receive(self, name, msg):
        try:
            jpeg = encode_preview(name, msg)
        except (ValueError, TypeError, cv2.error):
            return
        with self.condition:
            self.latest[name] = (time.monotonic(), jpeg)
            self.condition.notify_all()

    def serve(self, handler):
        name = urlsplit(handler.path).path.removeprefix("/stream/")
        if name not in TOPICS:
            handler.send_error(404)
            return
        with self.condition:
            if sum(self.clients.values()) >= 16 or self.stopped:
                handler.send_error(503)
                return
            self.clients[name] += 1
        try:
            handler.connection.settimeout(5)
            handler.send_response(200)
            handler.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            handler.send_header("Cache-Control", "no-store")
            handler.end_headers()
            last = None
            while True:
                with self.condition:
                    self.condition.wait_for(lambda: self.stopped or self.latest.get(name) is not last,
                                            timeout=1)
                    if self.stopped:
                        break
                    current = self.latest.get(name)
                    fresh = current and time.monotonic() - current[0] < STALE_SECONDS
                    if fresh and current is last:
                        continue
                    last = current
                    jpeg = current[1] if fresh else self.waiting
                state = "live" if fresh else "waiting"
                header = (f"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {len(jpeg)}\r\n"
                          f"X-Frame-State: {state}\r\n\r\n").encode("ascii")
                handler.wfile.write(header + jpeg + b"\r\n")
        except (BrokenPipeError, ConnectionResetError, TimeoutError):
            pass
        finally:
            with self.condition:
                self.clients[name] -= 1

    def close(self):
        with self.condition:
            self.stopped = True
            self.condition.notify_all()
        self.executor.shutdown()
        self.thread.join()
        self.node.destroy_node()
        self.context.shutdown()
