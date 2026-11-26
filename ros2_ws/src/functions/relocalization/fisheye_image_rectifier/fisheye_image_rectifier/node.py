"""Rectify monocular images using a topic calibration or a portable YAML file."""

from pathlib import Path
from tempfile import NamedTemporaryFile

import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
import yaml


def make_maps(cal):
    size = (cal["width"], cal["height"])
    if any(type(x) is not int or not 0 < x <= 8192 for x in size):
        raise ValueError("invalid calibration dimensions")
    k = np.asarray(cal["k"], dtype=float).reshape(3, 3)
    d = np.asarray(cal["d"], dtype=float)
    if (not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0
            or not np.allclose(k[2], [0, 0, 1]) or not np.allclose([k[0, 1], k[1, 0]], 0)):
        raise ValueError("invalid or unsupported intrinsic matrix")
    model = cal["distortion_model"]
    lengths = {"equidistant": (4,), "plumb_bob": (4, 5), "rational_polynomial": (8,)}
    if d.ndim != 1 or len(d) not in lengths.get(model, ()) or not np.isfinite(d).all():
        raise ValueError(f"unsupported distortion model or coefficients: {model!r}")
    camera = cv2.fisheye if model == "equidistant" else cv2
    maps = camera.initUndistortRectifyMap(k, d, np.eye(3), k, size, cv2.CV_16SC2)
    return maps


class Rectifier(Node):
    def __init__(self):
        super().__init__("fisheye_rectifier")
        default = Path(get_package_share_directory("fisheye_image_rectifier")) / "config/rectifier.yaml"
        path = Path(self.declare_parameter("config_file", str(default)).value).expanduser().resolve()
        config = yaml.safe_load(path.read_text())
        self.crop = {key: config.get(key, 1.0)
                     for key in ("crop_width_ratio", "crop_height_ratio")}
        for key, ratio in self.crop.items():
            if type(ratio) not in (int, float) or not 0 < ratio <= 1:
                raise ValueError(f"{key} must be a number in (0, 1]")
        self.snapshot = path.with_name("camera_info_manual.yaml")
        self.cal = self.maps = self.saved = None
        self.frame = ""
        self.bridge = CvBridge()
        self.images = self.create_publisher(Image, "image_rect", qos_profile_sensor_data)
        self.infos = self.create_publisher(CameraInfo, "camera_info_rect", qos_profile_sensor_data)
        mode = config["mode"]
        if type(mode) is not int or mode not in (0, 1):
            raise ValueError("mode must be 0 or 1")
        if mode == 1:
            self.cal = config["manual"]
            self.maps = make_maps(self.cal)
        else:
            if path == self.snapshot:
                raise ValueError("use a different filename for the active automatic config")
            self.create_subscription(CameraInfo, "camera_info", self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, "image_raw", self.on_image, qos_profile_sensor_data)

    def warn(self, message):
        self.get_logger().warning(message, throttle_duration_sec=5.0)

    def on_info(self, msg):
        cal = dict(width=msg.width, height=msg.height, distortion_model=msg.distortion_model,
                   k=msg.k.tolist(), d=list(msg.d))
        self.frame = msg.header.frame_id
        if cal != self.cal:
            try:
                self.maps = make_maps(cal)
            except (ValueError, cv2.error) as error:
                self.maps = self.cal = None
                self.warn(f"Waiting for valid CameraInfo: {error}")
                return
            self.cal = cal
        if self.saved != cal:
            tmp = None
            try:
                with NamedTemporaryFile(mode="w", dir=self.snapshot.parent, delete=False) as output:
                    tmp = Path(output.name)
                    yaml.safe_dump({"mode": 1, **self.crop, "manual": cal}, output, sort_keys=False)
                tmp.replace(self.snapshot)
                self.saved = cal
            except OSError as error:
                self.warn(f"Cannot export {self.snapshot}: {error}")
            finally:
                if tmp is not None:
                    tmp.unlink(missing_ok=True)

    def on_image(self, msg):
        if self.maps is None:
            self.warn("Waiting for calibrated camera_info")
            return
        if ((msg.width, msg.height) != (self.cal["width"], self.cal["height"])
                or (self.frame and self.frame != msg.header.frame_id)):
            self.warn("Image dimensions or frame differ from calibration")
            return
        try:
            image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            width = max(1, round(msg.width * self.crop["crop_width_ratio"]))
            height = max(1, round(msg.height * self.crop["crop_height_ratio"]))
            left = (msg.width - width) // 2
            top = (msg.height - height) // 2
            # Select the central output pixels directly from the rectification maps.
            region = np.s_[top:top + height, left:left + width]
            rect = cv2.remap(image, self.maps[0][region], self.maps[1][region], cv2.INTER_LINEAR)
            out = self.bridge.cv2_to_imgmsg(rect, encoding="bgr8")
        except (CvBridgeError, cv2.error) as error:
            self.warn(f"Cannot rectify image: {error}")
            return
        out.header = msg.header
        k = list(self.cal["k"])
        k[2] -= left
        k[5] -= top
        info = CameraInfo(header=msg.header, width=width, height=height,
                          distortion_model="plumb_bob", d=[0.0] * 5, k=k)
        info.r = np.eye(3).ravel().tolist()
        info.p = np.column_stack((np.reshape(info.k, (3, 3)), np.zeros(3))).ravel().tolist()
        self.infos.publish(info)
        self.images.publish(out)


def main():
    rclpy.init()
    node = Rectifier()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
