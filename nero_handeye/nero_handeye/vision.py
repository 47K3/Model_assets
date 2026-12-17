"""Pose of a complete, stationary chessboard in an RGB optical frame."""

import cv2
import numpy as np


def _degrees(a, b):
    cosine = (np.trace(a.T @ b) - 1.0) * 0.5
    return float(np.degrees(np.arccos(np.clip(cosine, -1, 1))))


def _check_edges(gray, grid):
    """Test contrast and transition width in both directions on the board itself."""
    for g in (grid, grid.transpose(1, 0, 2)):
        if np.min(np.linalg.norm(np.diff(g, axis=1), axis=2)) < 10:
            raise ValueError("角点间距不足 10 px，请让棋盘占据更多画面")
        # Cross each black/white boundary halfway between adjacent corners.
        mid = (g[1:] + g[:-1]) * 0.5
        step = np.gradient(mid, axis=1)
        pitch = np.linalg.norm(step, axis=2, keepdims=True)
        direction = step / np.maximum(pitch, 1e-8)
        # +/-40% of a square measures contrast. +/-1 px measures sharpness.
        side = np.minimum(0.4 * pitch, 10)
        locations = np.stack([mid - side * direction, mid + side * direction,
                              mid - direction, mid + direction], axis=0)
        pixels = cv2.remap(gray, locations.reshape(4, -1, 2).astype(np.float32),
                           None, cv2.INTER_LINEAR).astype(float)
        contrast = np.abs(pixels[1] - pixels[0])
        if np.median(contrast) < 45:
            raise ValueError("棋盘对比度不足，请检查照明与反光")
        if np.median(np.abs(pixels[3] - pixels[2]) / np.maximum(contrast, 1)) < 0.30:
            raise ValueError("棋盘边缘模糊，请检查对焦、曝光及相机是否停稳")


def _choose_order(T, grid, expected):
    """Rotate the indexing about the centre. A square board has four choices."""
    if expected is None:
        return T, grid
    quarter = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
    turns = range(4) if grid.shape[0] == grid.shape[1] else (0, 2)
    variants = [(k, T[:3, :3] @ np.linalg.matrix_power(quarter, k)) for k in turns]
    k, rotation = min(variants, key=lambda pair: _degrees(pair[1], expected[:3, :3]))
    T[:3, :3] = rotation
    return T, np.rot90(grid, k)


def _pose(gray, K, D, cols, rows, square_m, expected):
    # Try the unmodified intensities first. Histogram equalisation can move
    # individual corners on clean, high-contrast prints.
    ok, points = cv2.findChessboardCornersSB(
        gray, (cols, rows), flags=cv2.CALIB_CB_ACCURACY)
    if not ok:
        ok, points = cv2.findChessboardCornersSB(
            gray, (cols, rows), flags=cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_ACCURACY)
    if not ok or points is None or len(points) != cols * rows:
        raise ValueError("未识别完整棋盘，请检查内角点列数、行数与留白")
    grid = points.reshape(rows, cols, 2).astype(float)
    if not np.isfinite(grid).all():
        raise ValueError("角点包含非有限坐标")
    _check_edges(gray, grid)
    # Refine on the original pixels. The detector's normalized image can
    # bias corner locations when a nearly white background contains noise.
    refined = cv2.cornerSubPix(
        gray, grid.reshape(-1, 1, 2).astype(np.float32), (4, 4), (-1, -1),
        (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.001)
    ).reshape(rows, cols, 2).astype(float)
    if not np.isfinite(refined).all() or np.max(np.linalg.norm(refined - grid, axis=2)) > 2:
        raise ValueError("角点细化偏差过大，请检查反光、运动模糊或局部遮挡")
    grid = refined
    # Give the board a consistent handedness, with +Z into the visible side.
    if np.linalg.det([grid[0, -1] - grid[0, 0], grid[-1, 0] - grid[0, 0]]) < 0:
        grid = grid[:, ::-1]
    uv = np.ascontiguousarray(grid.reshape(-1, 2))
    xyz = np.zeros((cols * rows, 3))
    xyz[:, :2] = (np.indices((rows, cols))[::-1].reshape(2, -1).T
                  - [(cols - 1) / 2, (rows - 1) / 2]) * square_m
    # The printed pattern extends one square past the outermost inner corners.
    outer = np.array([[-1., -1., 0.], [1., -1., 0.], [1., 1., 0.], [-1., 1., 0.]])
    outer *= [square_m * (cols + 1) / 2, square_m * (rows + 1) / 2, 1.]

    solutions = []
    # IPPE exposes the second planar solution. Iterative PnP also handles
    # the exact front-facing limit where IPPE may have no finite answer.
    for method in (cv2.SOLVEPNP_IPPE, cv2.SOLVEPNP_ITERATIVE):
        try:
            _, rvecs, tvecs, *_ = cv2.solvePnPGeneric(xyz, uv, K, D, flags=method)
        except cv2.error:
            continue
        for rv, tv in zip(rvecs, tvecs):
            if not np.isfinite([rv, tv]).all():
                continue
            rv, tv = cv2.solvePnPRefineLM(xyz, uv, K, D, rv, tv)
            if not np.isfinite([rv, tv]).all():
                continue
            rot = cv2.Rodrigues(rv)[0]
            t = tv.reshape(3)
            if np.min(outer @ rot[2] + t[2]) <= 0 or rot[:, 2] @ t < 0.25 * np.linalg.norm(t):
                continue
            border = cv2.projectPoints(outer, rv, tv, K, D)[0].reshape(-1, 2)
            if not np.all((border >= 4) & (border < np.array(gray.shape[::-1]) - 4)):
                continue
            projected = cv2.projectPoints(xyz, rv, tv, K, D)[0].reshape(-1, 2)
            rms = float(np.sqrt(np.mean(np.sum((projected - uv) ** 2, axis=1))))
            if np.isfinite(rms):
                T = np.eye(4)
                T[:3, :3], T[:3, 3] = rot, t
                solutions.append((rms, T))
    if not solutions:
        raise ValueError("棋盘投影越界、倾角过大或未得到正深度解")
    solutions.sort(key=lambda item: item[0])
    rms, best = solutions[0]
    if rms > 0.5:
        raise ValueError(f"角点重投影 RMS 为 {rms:.3f} px，超过 0.5 px")
    for other_rms, other in solutions[1:]:
        if other_rms - rms < 0.05 and (
            _degrees(other[:3, :3], best[:3, :3]) > 1.0 or
            np.linalg.norm(other[:3, 3] - best[:3, 3]) > 0.001
        ):
            raise ValueError("平面位姿双解接近，请略微倾斜视角后重试")
    best, grid = _choose_order(best, grid, expected)
    if expected is not None and (
        _degrees(best[:3, :3], expected[:3, :3]) > 25 or
        np.linalg.norm(best[:3, 3] - expected[:3, 3]) > 0.060
    ):
        raise ValueError("与预测棋盘位姿相差过大，请检查棋盘是否移动、TF 和角点编号")
    return {"T_camera_board": best, "reproj_px": rms,
            "corners": np.ascontiguousarray(grid.reshape(-1, 2))}


def detect(gray, K, D, cols, rows, square_m, expected=None):
    """Detect one complete conventional chessboard or raise ValueError.

    cols and rows count *inner* corners. K and D describe the input pixels
    (OpenCV pinhole camera, use zero distortion for rectified images).
    The board origin is its centre, +X runs across columns, +Y along rows.
    For every view after the first, pass the predicted camera <- board pose
    based on the same reference view to preserve corner numbering. Prediction
    only chooses numbering and checks plausibility. It never fits the pose.
    """
    gray = np.asarray(gray)
    K = np.asarray(K, dtype=float)
    D = np.asarray([] if D is None else D, dtype=float).ravel()
    if gray.ndim != 2 or gray.dtype != np.uint8 or min(gray.shape) < 32:
        raise ValueError("需要 uint8 单通道图像")
    if (not all(isinstance(n, (int, np.integer)) and n >= 3 for n in (cols, rows))
            or not np.isfinite(square_m) or square_m <= 0):
        raise ValueError("内角点各方向至少 3 个，格长必须为正数，单位 m")
    if (K.shape != (3, 3) or not np.isfinite(K).all() or min(K[0, 0], K[1, 1]) <= 0
            or not np.allclose(K[2], [0, 0, 1]) or not np.isfinite(D).all()
            or len(D) not in (0, 4, 5, 8, 12, 14)):
        raise ValueError("请检查与当前彩色图像匹配的针孔相机内参和畸变系数")
    if expected is not None:
        expected = np.asarray(expected, dtype=float)
        if (expected.shape != (4, 4) or not np.isfinite(expected).all()
                or not np.allclose(expected[3], [0, 0, 0, 1])
                or not np.allclose(expected[:3, :3].T @ expected[:3, :3], np.eye(3), atol=1e-5)
                or np.linalg.det(expected[:3, :3]) < 0):
            raise ValueError("预测位姿必须是 4×4 刚体变换")
    try:
        return _pose(gray, K, D, cols, rows, square_m, expected)
    except cv2.error as exc:
        raise ValueError(f"OpenCV 棋盘检测失败。{exc}") from exc
