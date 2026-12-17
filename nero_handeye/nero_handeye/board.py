"""Physical coordinates of the printed pattern, centred on the board."""
import numpy as np


# Black/white pattern on the measured print, excluding the A4 margins.
PRINT_MM = (219.0, 153.0)
INNER = (9, 6)


def pitch_xy(size):
    """Accept legacy square pitch or a (column, row) pair in the same units."""
    xy = np.asarray(size, dtype=float)
    if xy.ndim == 0:
        xy = np.repeat(xy, 2)
    if xy.shape != (2,) or not np.isfinite(xy).all() or np.any(xy <= 0):
        raise ValueError("横纵格距必须为有限正数")
    return float(xy[0]), float(xy[1])


def checked_pitch_mm(xy):
    if np.shape(xy) != (2,):
        raise ValueError("measured_pitch_mm 需要按横向、纵向填写两个格距")
    sx, sy = pitch_xy(xy)
    if abs(sx - sy) > 0.002 * min(sx, sy):
        raise ValueError("横纵格距相差超过 0.2%，请复测并检查纸张是否变形")
    return [sx, sy]


def measured_pitch(width_mm, height_mm):
    cols, rows = INNER
    sx, sy = width_mm / (cols + 1), height_mm / (rows + 1)
    if not (20 <= sx <= 24 and 20 <= sy <= 24):
        raise ValueError("配套打印件的格距应在 20 至 24 mm 之间，请核对测量值")
    return checked_pitch_mm((sx, sy))


def inner_points(cols, rows, pitch_m):
    """Row-major points corresponding to OpenCV's detected inner corners."""
    indices = np.indices((rows, cols))[::-1].reshape(2, -1).T
    xyz = np.zeros((cols * rows, 3))
    xyz[:, :2] = (indices - [(cols - 1) / 2, (rows - 1) / 2]) * pitch_xy(pitch_m)
    return xyz


def half_extents(cols, rows, pitch_m):
    sx, sy = pitch_xy(pitch_m)
    return np.array([(cols + 1) * sx / 2, (rows + 1) * sy / 2, 0.0])


def outer_corners(cols, rows, pitch_m):
    return half_extents(cols, rows, pitch_m) * [
        [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]]


def board_info(pattern):
    cols, rows, pitch_m = pattern
    return dict(inner_corners=[cols, rows],
                pitch_mm=[p * 1000 for p in pitch_xy(pitch_m)],
                pattern_mm=(half_extents(*pattern)[:2] * 2000).tolist())
