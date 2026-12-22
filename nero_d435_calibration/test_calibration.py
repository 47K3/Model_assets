"""Offline regression checks against the published calibration and full URDF."""

import hashlib
import json
import subprocess
import sys
import tempfile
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
            ("camera_calibration.json", "9bdd90009b13246ec3cc752b577ed17d7e2ee4556739f6a4275e4c548bcd0579"),
            ("base_to_flange.urdf", "605db4afeb7eb863f0f04dfae6b4f921c721ec6da0205290c165c8a5182a9749"),
        ]:
            data = (HERE / name).read_bytes().replace(b"\r\n", b"\n")
            self.assertEqual(hashlib.sha256(data).hexdigest(), expected)
        cfg = cal.load_calibration()
        self.assertFalse(cfg["automatic_execution_allowed"])
        self.assertIs(cfg["post_rezero_verified"], True)
        self.assertIs(cfg["hand_eye_validated"], True)
        record = cfg["calibration_acceptance"]
        self.assertEqual(record["status"], "accepted")
        self.assertEqual(record["basis"], "user_declaration")
        self.assertEqual(record["calibration_id"], cfg["calibration_id"])
        self.assertEqual(record["use"], cfg["use"])
        self.assertEqual(record["scope"], ["post_rezero", "hand_eye"])
        self.assertFalse(cfg["absolute_accuracy_verified"])
        self.assertIsNone(cfg["validation"]["consistency_pass"])
        self.assertEqual(cfg["validation"]["evaluation_mode"], "report_only")
        self.assertNotIn("check_limits", cfg["validation"])
        obs = (HERE / "observations_20261222.json").read_bytes().replace(b"\r\n", b"\n")
        self.assertEqual(hashlib.sha256(obs).hexdigest(), cfg["provenance"]["post_rezero_observations_sha256"])

    def test_replay_if_installed(self):
        try:
            if __package__:
                from .replay import replay
            else:
                from replay import replay
        except ModuleNotFoundError as exc:
            if exc.name not in {"numpy", "cv2", "scipy"}:
                raise
            self.skipTest("Optional replay dependencies are not installed")
        result = replay()
        expected = cal.load_calibration()["validation"]["post_rezero_recheck"]
        self.assertEqual(result["calibration_acceptance"], cal.load_calibration()["calibration_acceptance"])
        self.assertIsNone(result["consistency_pass"])
        self.assertEqual(result["observed_frames"], 85)
        self.assertEqual([r["view"] for r in result["per_view"]], list(range(2, 15)))
        for key in ("rms_mm", "max_mm", "rms_deg", "reprojection_rms_px",
                    "return_mm", "home_return_mm", "table_z_rms_mm"):
            self.assertAlmostEqual(result[key], expected[key], delta=1e-4)

    def test_direct_zip_with_standard_library(self):
        if __package__:
            from .build_release import build
        else:
            from build_release import build
        with tempfile.TemporaryDirectory() as directory:
            archive = build(directory)
            command = [sys.executable, "-I", "-S", str(archive)]
            version = subprocess.check_output(command + ["--version"], cwd=directory, text=True)
            self.assertIn(cal.__version__, version)
            args = ["--q", *map(str, Q), "--pixel", "800", "420", "0.4"]
            res = json.loads(subprocess.check_output(command + args, cwd=directory))
            self.assert_xyz(res["point_base_m"], cal.pixel_to_base(Q, 800, 420, 0.4))
            self.assertEqual(res["package_version"], cal.__version__)
            self.assertEqual(res["calibration_acceptance"], cal.load_calibration()["calibration_acceptance"])
            self.assertIs(res["post_rezero_verified"], True)
            self.assertIs(res["hand_eye_validated"], True)
            self.assertIs(res["absolute_accuracy_verified"], False)
            self.assertFalse(res["automatic_execution_allowed"])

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
