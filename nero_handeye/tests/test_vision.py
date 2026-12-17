"""Synthetic projections. No ROS, physical camera or robot required."""

import unittest
from unittest.mock import patch

import cv2
import numpy as np

from nero_handeye.vision import detect


K = np.array([[810., 0., 480.], [0., 810., 360.], [0., 0., 1.]])
D = np.zeros(5)
SQUARE = 0.020
MEASURED_PITCH = (0.219 / 10, 0.153 / 7)


def render(cols=9, rows=6, rot=(0.22, -0.18, 0.09), pos=(0.014, -0.016, 0.48),
           outer_m=None):
    """Supersample a finite checkerboard behind a pinhole projection."""
    rv = np.array(rot, dtype=float)
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(rv)[0]
    T[:3, 3] = pos
    points = np.array([[-1., -1., 0.], [1., -1., 0.], [1., 1., 0.], [-1., 1., 0.]])
    width, height = outer_m or (SQUARE * (cols + 1), SQUARE * (rows + 1))
    points *= [width / 2, height / 2, 1.]
    projected = cv2.projectPoints(points, rv, T[:3, 3], K, D)[0].reshape(-1, 2)
    tiles = (np.indices((rows + 1, cols + 1)).sum(axis=0) % 2 * 220 + 15).astype(np.uint8)
    board = np.kron(tiles, np.ones((100, 100), dtype=np.uint8))
    h, w = board.shape
    src = np.float32([[0, 0], [w, 0], [w, h], [0, h]]) - 0.5
    H = cv2.getPerspectiveTransform(src, np.float32(projected * 3 + 1))
    large = cv2.warpPerspective(board, H, (2880, 2160), borderValue=235)
    gray = cv2.resize(large, (960, 720), interpolation=cv2.INTER_AREA)
    return cv2.GaussianBlur(gray, (5, 5), 0.8), T


def measured_corners(T):
    """Project the inner intersections of a 219 by 153 mm printed rectangle."""
    x = np.linspace(-109.5, 109.5, 11)[1:-1]
    y = np.linspace(-76.5, 76.5, 8)[1:-1]
    xy = np.stack(np.meshgrid(x, y), axis=-1).reshape(-1, 2)
    xyz = np.column_stack((xy, np.zeros(len(xy)))) / 1000
    return cv2.projectPoints(xyz, T[:3, :3], T[:3, 3], K, D)[0].reshape(-1, 2)


class BoardTests(unittest.TestCase):
    def test_scale_and_origin(self):
        gray, T = render()
        result = detect(gray, K, D, 9, 6, SQUARE)
        self.assertLess(result["reproj_px"], 0.3)
        self.assertEqual(result["corners"].shape, (54, 2))
        np.testing.assert_allclose(result["T_camera_board"][:3, 3], T[:3, 3], atol=0.001)

    def test_numbering(self):
        gray, T = render()
        first = detect(gray, K, D, 9, 6, SQUARE, T)
        raw = first["corners"][::-1].copy().reshape(-1, 1, 2)
        with patch.object(cv2, "findChessboardCornersSB", return_value=(True, raw)):
            second = detect(gray, K, D, 9, 6, SQUARE, T)
        np.testing.assert_allclose(second["corners"], first["corners"], atol=0.002)
        np.testing.assert_allclose(second["T_camera_board"], T, atol=0.006)

    def test_measured_rectangle_pose_and_numbering(self):
        gray, T = render(outer_m=(0.219, 0.153))
        result = detect(gray, K, D, 9, 6, MEASURED_PITCH, T)
        np.testing.assert_allclose(result["corners"], measured_corners(T), atol=0.5)
        np.testing.assert_allclose(result["T_camera_board"][:3, :3], T[:3, :3], atol=0.006)
        np.testing.assert_allclose(result["T_camera_board"][:3, 3], T[:3, 3], atol=0.001)

    def test_measured_pitches_are_not_averaged(self):
        gray, T = render(outer_m=(0.219, 0.153))
        projected = measured_corners(T)
        raw = projected[::-1].astype(np.float32).reshape(-1, 1, 2)
        # Exact reversed detections isolate PnP and numbering from image noise.
        with patch.object(cv2, "findChessboardCornersSB", return_value=(True, raw)), \
                patch.object(cv2, "cornerSubPix", return_value=raw):
            result = detect(gray, K, D, 9, 6, MEASURED_PITCH, T)
        self.assertLess(result["reproj_px"], 0.0001)
        np.testing.assert_allclose(result["corners"], projected, atol=0.0001, rtol=0)
        np.testing.assert_allclose(result["T_camera_board"], T, atol=1e-6, rtol=0)

    def test_near_normal_and_square(self):
        gray, T = render(7, 7, rot=(0., 0., 0.), pos=(0., 0., 0.48))
        T[:3, :3] = cv2.Rodrigues(np.array([0., 0., np.pi / 2]))[0]
        pose = detect(gray, K, None, 7, 7, SQUARE, T)["T_camera_board"]
        np.testing.assert_allclose(pose, T, atol=0.01)

    def test_reject_invalid_views(self):
        gray, T = render()
        with self.assertRaises(ValueError):
            detect(cv2.GaussianBlur(gray, (41, 41), 6), K, D, 9, 6, SQUARE)
        with self.assertRaises(ValueError):
            detect(gray[:, :550], K, D, 9, 6, SQUARE)
        T[0, 3] += 0.09
        with self.assertRaises(ValueError):
            detect(gray, K, D, 9, 6, SQUARE, T)
        with self.assertRaises(ValueError):
            detect(gray, K, D, 9, 6, -1)


if __name__ == "__main__":
    unittest.main()
