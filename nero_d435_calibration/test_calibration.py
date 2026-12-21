"""Offline regression checks against the published calibration and full URDF."""

import hashlib
import unittest
from pathlib import Path

if __package__:
    from . import calibration as cal
else:
    import calibration as cal


HERE = Path(__file__).resolve().parent
Q = [0.1, -1.1, -0.2, 1.7, -0.1, -0.15, 1.4]


class CalibrationTests(unittest.TestCase):
    def assert_xyz(self, point, expected):
        self.assertEqual(len(point), 3)
        for value, reference in zip(point, expected):
            self.assertAlmostEqual(value, reference, places=10)

    def test_release_data(self):
        # Normalize Git's optional line-ending conversion on Windows.
        for name, expected in [
            ("camera_calibration.json", "db737c9fc6737d46d36573338630d3b93dead66d2c86f1a0acf6a7a2817f456b"),
            ("base_to_flange.urdf", "605db4afeb7eb863f0f04dfae6b4f921c721ec6da0205290c165c8a5182a9749"),
        ]:
            data = (HERE / name).read_bytes().replace(b"\r\n", b"\n")
            self.assertEqual(hashlib.sha256(data).hexdigest(), expected)
        cfg = cal.load_calibration()
        self.assertFalse(cfg["automatic_execution_allowed"])
        self.assertFalse(cfg["post_rezero_verified"])

    def test_camera_pose_and_point(self):
        transform = cal.base_from_camera(Q)
        self.assertEqual(transform[-1], [0, 0, 0, 1])
        self.assert_xyz([row[3] for row in transform[:3]],
                        [0.031855316210, 0.028246155590, 0.521908708401])
        self.assert_xyz(cal.point_to_base(Q, [0.05, -0.03, 0.4]),
                        [-0.271427836730, 0.081843720108, 0.260094594533])

    def test_pixel(self):
        self.assert_xyz(cal.pixel_to_base(Q, 800, 420, 0.4),
                        [-0.231114044714, 0.092148881879, 0.219499414557])
        camera = cal.load_calibration()["camera"]
        u, v = camera["K"][0][2], camera["K"][1][2]
        self.assert_xyz(cal.pixel_to_base(Q, u, v, 0.4), cal.point_to_base(Q, [0, 0, 0.4]))

    def test_invalid_inputs(self):
        for angles in [Q[:-1], Q + [0], [float("nan")] * 7]:
            with self.assertRaises(ValueError):
                cal.base_from_camera(angles)
        for pixel in [(-1, 0, 1), (1280, 0, 1), (0, 720, 1), (1, 1, 0), (1, 1, float("inf"))]:
            with self.assertRaises(ValueError):
                cal.pixel_to_base(Q, *pixel)
        with self.assertRaises(ValueError):
            cal.point_to_base(Q, [0, 1])


if __name__ == "__main__":
    unittest.main()
