"""Exercise ROS callback pairing and pixel handling without an executor."""

import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import numpy as np

from nero_handeye.camera import Camera


NOW = 5_000_000_000


def messages(stamp=NOW, encoding="rgb8"):
    # Padded sensor rows of pure red pixels.
    pixel = [255, 0, 0] if encoding.startswith("rgb") else [0, 0, 255]
    if "a" in encoding:
        pixel.append(40)
    row = bytes(pixel * 64 + [255, 255])

    def header():
        sec, nsec = divmod(stamp, 1_000_000_000)
        return NS(stamp=NS(sec=sec, nanosec=nsec), frame_id="camera_color_optical_frame")

    image = NS(header=header(), encoding=encoding, width=64, height=48, step=len(row), data=row * 48)
    info = NS(header=header(), height=48, width=64, distortion_model="plumb_bob", d=[0.] * 5,
              k=[60., 0., 32., 0., 60., 24., 0., 0., 1.], binning_x=0, binning_y=0,
              roi=NS(x_offset=0, y_offset=0, height=0, width=0))
    return image, info


class CameraTests(unittest.TestCase):
    def make_camera(self):
        handlers = {}
        profile = object()

        def subscribe(msg_type, topic, callback, qos):
            self.assertIs(qos, profile)
            handlers[topic] = callback

        node = NS(create_subscription=subscribe, get_clock=lambda: NS(now=lambda: NS(nanoseconds=NOW)))
        modules = {"rclpy.qos": NS(qos_profile_sensor_data=profile),
                   "sensor_msgs.msg": NS(CameraInfo=object, Image=object)}
        with patch.dict(sys.modules, modules):
            camera = Camera(node, "/rgb", "/info")
        return camera, handlers["/rgb"], handlers["/info"]

    def test_formats_and_no_reuse(self):
        for encoding in ("rgb8", "bgr8", "rgba8", "bgra8"):
            camera, send_image, send_info = self.make_camera()
            image, info = messages(encoding=encoding)
            send_info(info)
            send_image(image)
            frame = camera.get(NOW)
            self.assertEqual(frame["stamp_ns"], NOW)
            self.assertEqual(frame["gray"].shape, (48, 64))
            self.assertTrue(np.all(frame["gray"] == 76))
            self.assertEqual(frame["K"][1, 2], 24)
            self.assertEqual(frame["D"].shape, (5,))
            with self.assertRaises(RuntimeError):
                camera.get(NOW, 0.01)

    def test_exact_time_and_earliest_stamp(self):
        camera, send_image, send_info = self.make_camera()
        send_image(messages(NOW - 1)[0])
        send_info(messages(NOW)[1])
        with self.assertRaises(RuntimeError):
            camera.get(NOW - 1, 0.01)
        send_info(messages(NOW - 1)[1])
        with self.assertRaises(RuntimeError):
            camera.get(NOW, 0.01)
        send_image(messages(NOW)[0])
        self.assertEqual(camera.get(NOW)["stamp_ns"], NOW)

    def test_bad_clock(self):
        for ns in (0, NOW - 500_000_000, NOW + 500_000_000):
            camera, send_image, send_info = self.make_camera()
            image, info = messages(ns)
            send_image(image)
            send_info(info)
            with self.assertRaises(RuntimeError):
                camera.get(0, 0.02)

    def test_reject_metadata_and_buffer_errors(self):
        for key, value in [("width", 65), ("k", [0.] * 9), ("distortion_model", "equidistant"),
                           ("d", [1]), ("frame_id", "camera_depth_optical_frame"), ("step", 10),
                           ("encoding", "16UC1"), ("data", b"")]:
            with self.subTest(key=key):
                camera, send_image, send_info = self.make_camera()
                image, info = messages()
                if key == "frame_id":
                    image.header.frame_id = info.header.frame_id = value
                else:
                    setattr(info if hasattr(info, key) else image, key, value)
                send_image(image)
                send_info(info)
                with self.assertRaises(RuntimeError):
                    camera.get(NOW, 0.05)

    def test_calibration_change(self):
        camera, send_image, send_info = self.make_camera()
        image, info = messages(NOW - 1)
        send_image(image)
        send_info(info)
        camera.get(0)
        image, info = messages(NOW)
        info.k[0] += 1
        send_info(info)
        send_image(image)
        with self.assertRaises(RuntimeError):
            camera.get(NOW)


if __name__ == "__main__":
    unittest.main()
