"""URDF FK, local damped IK, board-centred views. No ROS or hardware IO."""
import xml.etree.ElementTree as ET
import math
from pathlib import Path
import cv2
import numpy as np
from scipy.spatial.transform import Rotation as Rot

NAMES = [f"joint{i}" for i in range(1, 8)]


def matrix(R, t):
    out = np.eye(4)
    out[:3, :3] = R
    out[:3, 3] = t
    return out


def angle(T):
    return float(Rot.from_matrix(T[:3, :3]).magnitude())


def numbers(node, key):
    return np.array([float(x) for x in node.get(key, "0 0 0").split()])


class Model:
    def __init__(self, root):
        self.urdf = Path(root) / "urdf/nero_d435.ros.urdf"
        self.srdf = Path(root) / "config/nero_d435.srdf"
        robot = ET.parse(self.urdf)
        joints = {j.find("child").get("link"):j for j in robot.findall("joint")}

        def chain(last, first):
            parts = []
            while last != first:
                j = joints[last]
                origin = j.find("origin")
                A = matrix(Rot.from_euler("xyz", numbers(origin, "rpy")).as_matrix(),
                           numbers(origin, "xyz")) if origin is not None else np.eye(4)
                parts.append((j, A))
                last = j.find("parent").get("link")
                if len(parts) > 40:
                    raise ValueError("URDF chain")
            return parts[::-1]

        names, limits, self.parts = [], [], []
        for j, A in chain("flange_link", "base_link"):
            axis = None
            if j.get("type") != "fixed":
                if j.get("type") != "revolute":
                    raise ValueError("unexpected joint")
                axis = numbers(j.find("axis"), "xyz")
                axis /= np.linalg.norm(axis)
                names.append(j.get("name"))
                lim = j.find("limit")
                limits.append([float(lim.get(k)) for k in ("lower", "upper")])
            self.parts.append((A, axis))
        if names != NAMES:
            raise ValueError("需要 Nero 七轴模型")
        self.lo, self.hi = np.array(limits).T
        self.X = np.eye(4)
        for j, A in chain("nero_camera_color_optical_frame", "flange_link"):
            if j.get("type") != "fixed":
                raise ValueError("D435 必须固定在法兰上")
            self.X = self.X @ A

    def fk(self, q, jac=False):
        T = np.eye(4)
        origins, axes = [], []
        for A, axis in self.parts:
            T = T @ A
            if axis is not None:
                origins.append(T[:3, 3].copy())
                axes.append(T[:3, :3] @ axis)
                T[:3, :3] = T[:3, :3] @ Rot.from_rotvec(q[len(axes)-1]*axis).as_matrix()
        if not jac:
            return T
        return T, np.c_[np.cross(axes, T[:3, 3]-origins), axes].T

    def check(self, q, seed):
        if np.shape(q) != (7,) or not np.isfinite(q).all():
            raise ValueError("无效关节角")
        if np.any(q < self.lo+0.02) or np.any(q > self.hi-0.02):
            raise ValueError("距离关节限位不足 0.02 rad")
        if np.max(np.abs(q-seed)) > 0.6 or np.linalg.norm(q-seed) > 0.95:
            raise ValueError("超出局部采样区")

    def ik(self, target, seed):
        q = seed.copy()
        for _ in range(45):
            T, J = self.fk(q, True)
            dr = Rot.from_matrix(target[:3,:3] @ T[:3,:3].T).as_rotvec()
            dt = target[:3,3]-T[:3,3]
            if np.linalg.norm(dt) < 0.0004 and np.linalg.norm(dr) < 0.001:
                try:
                    self.check(q, seed)
                    return q
                except ValueError:
                    return None
            J[3:] *= 0.22
            v = np.r_[dt, 0.22*dr]
            step = J.T @ np.linalg.solve(J @ J.T + 0.00012*np.eye(6), v)
            q = np.clip(q + step/max(1., np.max(np.abs(step))/0.10),
                        self.lo+0.025, self.hi-0.025)
        return None


def visible(C, frame, pattern):
    cols, rows, size = pattern
    outer = np.array([[-1.,-1.,0.],[1.,-1.,0.],[1.,1.,0.],[-1.,1.,0.]])
    outer *= [size*(cols+1)/2, size*(rows+1)/2, 1]
    if np.min(outer @ C[2,:3] + C[2,3]) < 0.13:
        return False
    px = cv2.projectPoints(outer, cv2.Rodrigues(C[:3,:3])[0],
                           C[:3,3], frame["K"], frame["D"])[0].reshape(-1,2)
    extent = np.array(frame["gray"].shape[::-1])
    return bool(np.all((px > extent*0.04) & (px < extent*0.96)))


def candidates(model, seed, C, frame, pattern):
    """Orbit the observed centre while varying tilt, camera roll, range and framing."""
    model.check(seed, seed)
    A = model.fk(seed) @ model.X
    board = A @ C
    invX = np.linalg.inv(model.X)
    # Interleave small and larger angles. More alternatives than requested.
    for i in range(128):
        phi = i*math.pi*(3-math.sqrt(5))
        tilt = math.radians([6, 12, 9, 15, 8, 13, 10, 17][i%8])
        u = tilt*math.cos(phi)
        v = tilt*math.sin(phi)
        R = Rot.from_rotvec([u, v, 0.19*math.sin(1.7*i)]).as_matrix()
        shift = np.array([0.012*math.sin(phi*2), 0.010*math.cos(phi*3),
                          0.022*math.cos(1.13*i)])
        target = A @ matrix(R, C[:3,3]-R @ (C[:3,3]+shift)) @ invX
        q = model.ik(target, seed)
        if q is not None:
            view = np.linalg.inv(model.fk(q) @ model.X) @ board
            if visible(view, frame, pattern):
                yield q


def segment(a, b):
    # Check the start as well as the end and sample at <= 0.005 rad/joint.
    n = max(1, math.ceil(np.max(np.abs(a-b))/0.005))
    return np.linspace(a, b, n+1)


def route(model, seed, C, frame, pattern, clear):
    pool = []
    for q in candidates(model, seed, C, frame, pattern):
        if all(np.linalg.norm(q-x)>0.035 for x in pool) and clear(q):
            pool.append(q)
        if len(pool) >= 58:
            break
    path, current = [], seed
    while pool and len(path) < 40:
        pool.sort(key=lambda q: np.linalg.norm(current-q))
        for i, q in enumerate(pool):
            if np.max(np.abs(q-current)) > 0.42:
                continue
            if all(clear(p) for p in segment(current, q)):
                current = pool.pop(i)
                path.append(current)
                break
        else:
            break
    if len(path) < 24:
        raise RuntimeError(f"仅找到 {len(path)} 个连通视角，需至少 24 个。请检查场景、视野与关节余量，重新选择起点")
    return [{"split": "check" if i%3==1 else "fit", "q": q.tolist()}
            for i, q in enumerate(path)]
