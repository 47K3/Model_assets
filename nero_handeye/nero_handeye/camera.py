"""Thread-safe, exact-time reader for raw RealSense ROS 2 colour frames."""

from threading import Condition
import time

import cv2
import numpy as np


_FORMATS = {
    "rgb8": (3, cv2.COLOR_RGB2GRAY),
    "bgr8": (3, cv2.COLOR_BGR2GRAY),
    "rgba8": (4, cv2.COLOR_RGBA2GRAY),
    "bgra8": (4, cv2.COLOR_BGRA2GRAY),
}
_MAX_AGE_NS = 350_000_000
_MAX_LEAD_NS = 50_000_000


def _decode(image, info, stamp_ns):
    frame = image.header.frame_id
    if (frame != info.header.frame_id or
            not frame.endswith(("color_optical_frame", "rgb_optical_frame"))):
        raise RuntimeError("图像和内参必须来自相同的彩色光学坐标系")
    h, w, step = image.height, image.width, image.step
    if min(h, w) < 32 or (info.height, info.width) != (h, w):
        raise RuntimeError("图像和内参分辨率不匹配或图像过小")
    if (info.binning_x not in (0, 1) or info.binning_y not in (0, 1)
            or info.roi.x_offset or info.roi.y_offset
            or (info.roi.width, info.roi.height) not in ((0, 0), (w, h))):
        raise RuntimeError("请输入未裁剪、未合并像素的原始彩色图像及对应内参")
    if image.encoding not in _FORMATS:
        raise RuntimeError(f"不支持图像编码 {image.encoding}，需要 RGB/BGR/RGBA/BGRA 8 位原图")
    channels, conversion = _FORMATS[image.encoding]
    if step < w * channels or len(image.data) != h * step:
        raise RuntimeError("图像 step 或数据长度错误")
    model = info.distortion_model
    if {"plumb_bob": 5, "rational_polynomial": 8}.get(model) != len(info.d):
        raise RuntimeError(f"不支持的彩色畸变模型或系数个数 {model} / {len(info.d)}")
    K = np.array(info.k, dtype=float).reshape(3, 3)
    D = np.array(info.d, dtype=float)
    if (not np.isfinite(K).all() or not np.isfinite(D).all()
            or min(K[0, 0], K[1, 1]) <= 0
            or not (0 <= K[0, 2] < w and 0 <= K[1, 2] < h)
            or not np.allclose([K[0, 1], K[1, 0], *K[2]], [0, 0, 0, 0, 1])):
        raise RuntimeError("无效的彩色相机内参或畸变系数")
    raw = np.frombuffer(image.data, dtype=np.uint8).reshape(h, step)
    pixels = raw[:, :w * channels].reshape(h, w, channels)
    return {"stamp_ns": stamp_ns, "frame_id": frame, "gray": cv2.cvtColor(pixels, conversion),
            "K": K, "D": D, "distortion_model": model}


class Camera:
    """Spin the supplied node in another thread. Each pair is returned at most once."""

    def __init__(self, node, image_topic, info_topic):
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image

        self._clock = node.get_clock()
        self._condition = Condition()
        self._pending = ({}, {})
        self._pair = None
        self._last = 0
        self._error = None
        self._calibration = None
        self._subscriptions = (
            node.create_subscription(Image, image_topic, self._on_image, qos_profile_sensor_data),
            node.create_subscription(CameraInfo, info_topic, self._on_info, qos_profile_sensor_data),
        )

    def _on_image(self, msg):
        self._receive(0, msg)

    def _on_info(self, msg):
        self._receive(1, msg)

    def _receive(self, kind, msg):
        stamp = msg.header.stamp
        ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        with self._condition:
            if ns <= 0 or not 0 <= stamp.nanosec < 1_000_000_000:
                self._error = "图像或内参时间戳无效"
                self._condition.notify_all()
                return
            if ns <= self._last or (self._pair is not None and ns <= self._pair[0]):
                return
            mine, other = self._pending[kind], self._pending[1 - kind]
            if ns not in other:
                mine[ns] = (msg, time.monotonic_ns())
                if len(mine) > 5:
                    del mine[min(mine)]
                return
            mate, first_arrival = other.pop(ns)
            image, info = (mate, msg) if kind else (msg, mate)
            self._pair = (ns, image, info, first_arrival)
            self._condition.notify_all()

    def get(self, after_ns: int, timeout: float = 4.0):
        """Wait for an unused pair stamped at or after the ROS time after_ns."""
        deadline = time.monotonic() + timeout
        reason = "未收到时间戳完全一致的彩色原图和 CameraInfo，请检查话题与时钟"
        while True:
            with self._condition:
                if self._error is not None:
                    raise RuntimeError(self._error)
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise RuntimeError(f"采图超时。{reason}")
                if self._pair is None or self._pair[0] < after_ns:
                    self._condition.wait(remaining)
                    continue
                ns, image, info, arrival = self._pair
                self._pair, self._last = None, ns
            age = self._clock.now().nanoseconds - ns
            if age < -_MAX_LEAD_NS:
                raise RuntimeError("彩色图像时间戳领先 ROS 时间超过 50 ms，请检查时钟与 use_sim_time")
            if age > _MAX_AGE_NS or time.monotonic_ns() - arrival > _MAX_AGE_NS:
                reason = "彩色图像或配套内参延迟超过 350 ms，请检查时钟与图像链路"
                continue
            try:
                frame = _decode(image, info, ns)
            except (ValueError, TypeError, cv2.error) as exc:
                raise RuntimeError(f"彩色图像或内参解析失败。{exc}") from exc
            signature = (frame["frame_id"], frame["gray"].shape, frame["distortion_model"],
                         frame["K"].tobytes(), frame["D"].tobytes())
            if self._calibration is not None and signature != self._calibration:
                raise RuntimeError("采集过程中图像坐标系、分辨率或内参发生变化，请重新采集")
            self._calibration = signature
            return frame
