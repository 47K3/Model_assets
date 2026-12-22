"""Read-only NERO/D435 v1 RGB replay. Uses only the pinned local data files."""
import hashlib
import json

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

if __package__:
    from .calibration import _resource, base_from_camera, load_calibration
else:
    from calibration import _resource, base_from_camera, load_calibration


CFG = load_calibration()
SOURCE = CFG['provenance']
CAM = CFG['camera']
K, D = np.array(CAM['K']), np.array(CAM['D'])
BOARD = SOURCE['board_geometry']
NX, NY = BOARD['inner_corners']
IJ = np.indices((NY, NX))[::-1].reshape(2, -1).T
XY = (IJ - [(NX-1)/2, (NY-1)/2]) * np.array(BOARD['pitch_mm']) / 1000
OBJECT = np.c_[XY, np.zeros(len(XY))]


def board_pose(q_rad, uv_px):
    """Ordered 9 x 6 inner corners in raw 1280 x 720 RGB. Returns T_base_board and pixel RMS."""
    uv = np.ascontiguousarray(uv_px, dtype=np.float64)
    if (uv.shape != (len(OBJECT), 2) or not np.isfinite(uv).all()
            or (uv < 0).any() or (uv >= [CAM['width'], CAM['height']]).any()):
        raise ValueError('无效的彩色角点数据')
    ok, r, t = cv2.solvePnP(OBJECT, uv, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok or not np.isfinite(np.r_[r,t]).all() or t[2,0] <= 0:
        raise ValueError('棋盘位姿求解失败')
    C = np.eye(4)
    C[:3, :3] = cv2.Rodrigues(r)[0]
    C[:3, 3] = t.ravel()
    projection = cv2.projectPoints(OBJECT, r, t, K, D)[0].reshape(-1, 2)
    return np.asarray(base_from_camera(q_rad)) @ C, rms(np.linalg.norm(uv - projection, axis=1))


def rms(values):
    return float(np.sqrt(np.mean(np.square(values))))


def replay():
    raw = _resource('observations_20261222.json').replace(b'\r\n', b'\n')
    if hashlib.sha256(raw).hexdigest() != SOURCE['post_rezero_observations_sha256']:
        raise ValueError('复测数据与标定文件不匹配，请核对版本或文件完整性')
    series = json.loads(raw)
    if [s['view'] for s in series] != list(range(17)) or any(len(s['frames']) != 5 for s in series):
        raise ValueError('复测记录不完整')
    centers, rotations, px = [], [], []
    for s in series:
        group = []
        for frame in s['frames']:
            T, error = board_pose(**frame)
            group.append(T)
            px.append(error)
        group = np.array(group)
        centers.append(group[:, :3, 3].mean(axis=0) * 1000)
        rotations.append(Rotation.from_matrix(group[:, :3, :3]).mean().as_matrix())
    centers, rotations = np.array(centers), np.array(rotations)
    delta = np.linalg.norm(centers[2:15] - centers[1], axis=1)
    angle = np.degrees(Rotation.from_matrix(rotations[2:15] @ rotations[1].T).magnitude())
    return dict(calibration_id=CFG['calibration_id'],
                calibration_acceptance=CFG['calibration_acceptance'],
                post_rezero_verified=CFG['post_rezero_verified'],
                hand_eye_validated=CFG['hand_eye_validated'],
                evaluation_mode=CFG['validation']['evaluation_mode'],
                consistency_pass=CFG['validation']['consistency_pass'],
                automatic_execution_allowed=CFG['automatic_execution_allowed'],
                absolute_accuracy_verified=CFG['absolute_accuracy_verified'],
                observed_frames=len(px), reprojection_rms_px=rms(px),
                rms_mm=rms(delta), max_mm=float(max(delta)), rms_deg=rms(angle),
                return_mm=float(np.linalg.norm(centers[15]-centers[1])),
                home_return_mm=float(np.linalg.norm(centers[16]-centers[0])),
                table_z_rms_mm=rms(centers[2:15, 2]+12),
                per_view=[dict(view=i, mm=float(d), deg=float(a))
                          for i, (d, a) in enumerate(zip(delta, angle), 2)])


if __name__ == '__main__':
    print(json.dumps(replay(), indent=2, allow_nan=False))
