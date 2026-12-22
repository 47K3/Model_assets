import json
from pathlib import Path
import tempfile
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from nero_handeye.solver import solve, _save


def pose(t, angles):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_euler("xyz", angles, degrees=True).as_matrix()
    T[:3, 3] = t
    return T


def dataset(noisy=False):
    rng = np.random.default_rng(360)
    X = pose([0.073, -0.044, 0.042], [-20, 0, 89])
    Y = pose([0.35, 0.10, 0.03], [178, -1, -11])
    rows = []
    for i in range(40):
        C = pose(rng.uniform([-0.10, -0.09, 0.31], [-0.03, -0.02, 0.44]),
                 rng.uniform(-22, 22, 3))
        B = Y @ np.linalg.inv(C) @ np.linalg.inv(X)
        if noisy:
            C = C @ pose(rng.normal(0, 0.00015, 3), rng.normal(0, 0.03, 3))
        rows.append({
            "id": str(i), "split": "fit" if i % 4 else "check",
            "T_base_flange": B.tolist(), "T_camera_board": C.tolist(),
            "reproj_px": 0.12,
        })
    return X, Y, rows


class SolverTests(unittest.TestCase):
    def test_recovers_transform_and_does_not_overwrite(self):
        X, Y, rows = dataset()
        result = solve(rows)
        self.assertEqual(result["evaluation_mode"], "report_only")
        self.assertIsNone(result["consistency_pass"])
        self.assertNotIn("check_limits", result)
        self.assertLess(result["check"]["rms_mm"], 1e-5)
        self.assertFalse(result["absolute_accuracy_verified"])
        self.assertEqual(result["check"]["count"], 10)
        np.testing.assert_allclose(result["T_flange_camera"], X, atol=1e-7)
        np.testing.assert_allclose(result["T_base_board"], Y, atol=1e-7)
        with tempfile.TemporaryDirectory() as folder:
            first = _save(Path(folder), result)
            second = _save(Path(folder), {})
            self.assertNotEqual(first, second)
            self.assertEqual(json.loads(first.read_text(encoding="utf-8")), result)

    def test_holdout_cannot_change_fit_or_hide_constant_offset(self):
        _, _, rows = dataset(noisy=True)
        before = solve(rows)
        self.assertLess(before["check"]["rms_mm"], 1.5)
        for r in rows:
            if r["split"] == "check":
                r["T_base_flange"][0][3] += 0.004
        after = solve(rows)
        self.assertIsNone(after["consistency_pass"])
        self.assertGreater(after["check"]["rms_mm"], 3.0)
        np.testing.assert_allclose(before["T_flange_camera"], after["T_flange_camera"])
        np.testing.assert_allclose(before["T_base_board"], after["T_base_board"])

    def test_single_bad_point_is_reported_without_a_verdict(self):
        _, _, rows = dataset()
        rows[0]["T_base_flange"][2][3] += 0.0033
        report = solve(rows)
        self.assertIsNone(report["consistency_pass"])
        self.assertNotIn("check_limits", report)
        self.assertLess(report["check"]["rms_mm"], 1.5)
        self.assertAlmostEqual(report["check"]["max_mm"], 3.3, places=4)

    def test_single_rotation_axis_is_degenerate(self):
        _, _, rows = dataset()
        for i, row in enumerate(rows):
            row["T_base_flange"] = pose([0, 0, 0.1], [0, 0, i]).tolist()
        with self.assertRaisesRegex(ValueError, "旋转"):
            solve(rows)

    def test_invalid_inputs(self):
        _, _, rows = dataset()
        with self.assertRaisesRegex(ValueError, "check"):
            solve([r for r in rows if r["split"] == "fit"])
        bad = dict(rows[0], id="copy", split="fit")
        with self.assertRaisesRegex(ValueError, "重复"):
            solve(rows + [bad])
        rows[0]["T_camera_board"][0][0] = float("nan")
        with self.assertRaises(ValueError):
            solve(rows)


if __name__ == "__main__":
    unittest.main()
