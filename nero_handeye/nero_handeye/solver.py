"""Offline eye-in-hand calibration. Column vectors, metres, T_A_B maps B to A.

Only fit observations estimate X = T_flange_camera and Y = T_base_board.
Each held-out observation is scored against the *same* Y, without recentering.
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


def _transform(value, name):
    T = np.asarray(value, dtype=float)
    if T.shape != (4, 4) or not np.isfinite(T).all():
        raise ValueError(f"{name} 必须是有限的 4×4 矩阵")
    R = T[:3, :3]
    if (not np.allclose(T[3], [0, 0, 0, 1], atol=1e-8, rtol=0)
            or not np.allclose(R.T @ R, np.eye(3), atol=1e-5, rtol=0)
            or np.linalg.det(R) < 0):
        raise ValueError(f"{name} 刚体变换无效")
    if np.linalg.norm(T[:3, 3]) > 5:
        raise ValueError(f"{name} 平移超出 5 m，请检查是否误传毫米")
    return T


def _parse(samples):
    if not isinstance(samples, list):
        raise ValueError("samples.json 应为样本列表")
    sets = {"fit": [], "check": []}
    ids, poses = set(), []
    for i, s in enumerate(samples):
        if not isinstance(s, dict) or not {
            "split", "id", "T_base_flange", "T_camera_board", "reproj_px"
        }.issubset(s):
            raise ValueError(f"样本 {i} 缺少必要字段")
        key = str(s["id"])
        if not key.strip() or s["id"] is None or key in ids:
            raise ValueError(f"样本 {i} 编号为空或重复")
        ids.add(key)
        if s["split"] not in sets:
            raise ValueError(f"{key} split 应为 fit 或 check")
        px = float(s["reproj_px"])
        if not np.isfinite(px) or px < 0:
            raise ValueError(f"{key} 重投影误差无效")
        B = _transform(s["T_base_flange"], key + "/T_base_flange")
        C = _transform(s["T_camera_board"], key + "/T_camera_board")
        if C[2, 3] <= 0:
            raise ValueError(f"{key} 标定板应在相机前方，请检查变换方向")
        # Replaying a pose cannot increase the number of independent samples.
        if poses and np.min(np.linalg.norm(np.asarray(poses) - B, axis=(1, 2))) < 1e-6:
            raise ValueError(f"{key} 法兰位姿重复，请改用独立姿态")
        poses.append(B)
        sets[s["split"]].append((key, px, B, C))
    for name, n, angle in (("fit", 15, 2.0), ("check", 8, 1.0)):
        rows = sets[name]
        if len(rows) < n:
            raise ValueError(f"{name} 需要至少 {n} 组有效样本")
        # Rotations about one fixed axis leave a translation along it unobservable.
        R = np.stack([row[2][:3, :3] for row in rows])
        D = (R - R.mean(axis=0)).reshape(-1, 3)
        smallest = np.linalg.svd(D, compute_uv=False)[-1] / np.sqrt(len(rows))
        if smallest < np.deg2rad(angle):
            raise ValueError(f"{name} 旋转变化不足，请绕至少两个不平行的轴补采")
    return sets


def _pack(T):
    return np.r_[T[:3, 3], Rotation.from_matrix(T[:3, :3]).as_rotvec()]


def _unpack(v):
    T = np.eye(4)
    T[:3, 3] = v[:3]
    T[:3, :3] = Rotation.from_rotvec(v[3:]).as_matrix()
    return T


def _errors(boards, reference):
    dt_mm = 1000 * (boards[:, :3, 3] - reference[:3, 3])
    dr_deg = np.rad2deg(Rotation.from_matrix(
        reference[:3, :3].T @ boards[:, :3, :3]).as_rotvec())
    return dt_mm, dr_deg


def _fit(rows):
    B = np.stack([row[2] for row in rows])
    C = np.stack([row[3] for row in rows])

    def objective(p):
        dt, dr = _errors(B @ _unpack(p[:6]) @ C, _unpack(p[6:]))
        # Scale a 1 mm component and a 0.2 degree component equally.
        return np.c_[dt, dr / 0.2].ravel()

    args = [list(np.ascontiguousarray(a)) for T in (B, C)
            for a in (T[:, :3, :3], T[:, :3, 3:4])]
    candidates, scores = {}, {}
    for name in ("PARK", "HORAUD", "ANDREFF"):
        try:
            R, t = cv2.calibrateHandEye(
                *args, method=getattr(cv2, "CALIB_HAND_EYE_" + name))
            X = _transform(np.vstack([np.c_[R, t], [0, 0, 0, 1]]), name)
            boards = B @ X @ C
            Y = np.eye(4)
            Y[:3, 3] = np.median(boards[:, :3, 3], axis=0)
            Y[:3, :3] = Rotation.from_matrix(boards[:, :3, :3]).mean().as_matrix()
            p = np.r_[_pack(X), _pack(Y)]
            score = float(np.mean(np.hypot(1.0, objective(p)) - 1.0))
            if np.isfinite(score):
                scores[name], candidates[name] = score, p
        except (cv2.error, ValueError, np.linalg.LinAlgError):
            continue
    if not scores:
        raise ValueError("没有可用的手眼初值，请检查法兰反馈、角点顺序和旋转覆盖")
    best = min(scores, key=scores.get)
    fit = least_squares(objective, candidates[best], loss="soft_l1",
                        x_scale="jac", max_nfev=300)
    if not fit.success or not np.isfinite(fit.x).all():
        raise ValueError("非线性优化未收敛，未导出可用外参")
    X = _transform(_unpack(fit.x[:6]), "T_flange_camera")
    Y = _transform(_unpack(fit.x[6:]), "T_base_board")
    return X, Y, best, scores


def _metrics(rows, X, Y):
    dt, dr = _errors(np.stack([r[2] @ X @ r[3] for r in rows]), Y)
    mm, deg = np.linalg.norm(dt, axis=1), np.linalg.norm(dr, axis=1)
    return {
        "count": len(rows),
        "rms_mm": float(np.sqrt(np.mean(mm ** 2))),
        "max_mm": float(mm.max()),
        "rms_deg": float(np.sqrt(np.mean(deg ** 2))),
        "max_deg": float(deg.max()),
        "per_pose": [
            {"id": row[0], "reproj_px": row[1], "mm": float(d), "deg": float(a)}
            for row, d, a in zip(rows, mm, deg)
        ],
    }


def solve(samples: list[dict]) -> dict:
    """Return a JSON-compatible report. Never install the result as a live TF."""
    sets = _parse(samples)
    X, Y, best, scores = _fit(sets["fit"])
    fit = _metrics(sets["fit"], X, Y)
    check = _metrics(sets["check"], X, Y)
    limits = {"rms_mm": 1.5, "max_mm": 3.0, "rms_deg": 0.2}
    return {
        "convention": "T_A_B maps B to A, metres, camera = RGB optical",
        "T_flange_camera": X.tolist(),
        "T_base_board": Y.tolist(),
        "initial_method": best,
        "fit_initial_soft_l1_scores": scores,
        "fit": fit,
        "check": check,
        "check_limits": limits,
        "consistency_pass": all(check[k] <= v for k, v in limits.items()),
        "absolute_accuracy_verified": False,
        "note": "仅验证留出位姿下固定板的一致性。实际抓取精度需独立参考点实测。",
    }


def _save(folder, result):
    data = json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False)
    i = 0
    while True:
        path = folder / ("result.json" if not i else f"result_{i}.json")
        try:
            with path.open("x", encoding="utf-8") as f:
                f.write(data + "\n")
            return path
        except FileExistsError:
            i += 1


def main():
    parser = argparse.ArgumentParser(description="离线手眼标定与固定棋盘格一致性检验")
    parser.add_argument("samples", type=Path, help="采集目录中的 samples.json")
    path = parser.parse_args().samples
    try:
        result = solve(json.loads(path.read_text(encoding="utf-8-sig")))
        output = _save(path.parent, result)
    except (OSError, ValueError, TypeError, OverflowError, np.linalg.LinAlgError) as e:
        parser.exit(1, f"求解失败，{e}\n")
    stats = result["check"]
    passed = result["consistency_pass"]
    print(f"留出集一致性{'通过' if passed else '未通过'}，位置 RMS {stats['rms_mm']:.3f} mm，"
          f"最大 {stats['max_mm']:.3f} mm，姿态 RMS {stats['rms_deg']:.3f}°")
    print(result["note"])
    print(output)
    return 0 if passed else 2


if __name__ == "__main__":
    raise SystemExit(main())
