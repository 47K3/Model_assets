"""Nero RGB localization. Column vectors, metres, radians, joint1 through joint7."""

import json
import math
import pkgutil
import xml.etree.ElementTree as ET
from copy import deepcopy
from pathlib import Path

__version__ = "1.0.1"


def _resource(name):
    """Use the same bundled data from a release ZIP, module or unpacked directory."""
    if __package__:
        raw = pkgutil.get_data(__package__, name)
        if raw is None:
            raise FileNotFoundError(name)
        return raw
    return Path(__file__).resolve().with_name(name).read_bytes()


_CAL = json.loads(_resource("camera_calibration.json"))
_CORR = _CAL["joint_compensation"]


def load_calibration():
    """Return a private copy of the complete, matched calibration data."""
    return deepcopy(_CAL)


def _vector(values, n, name):
    try:
        data = tuple(float(x) for x in values)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f"{name} requires {n} finite numbers") from exc
    if isinstance(values, (str, bytes)) or len(data) != n or not all(map(math.isfinite, data)):
        raise ValueError(f"{name} requires {n} finite numbers")
    return data


def _mul(a, b):
    columns = list(zip(*b))
    return [[sum(x*y for x, y in zip(row, col)) for col in columns] for row in a]


def _origin(xyz, rpy):
    # URDF fixed-axis roll, pitch, yaw corresponds to Rz(yaw) Ry(pitch) Rx(roll).
    x, y, z = xyz
    cr, cp, cy = map(math.cos, rpy)
    sr, sp, sy = map(math.sin, rpy)
    return [
        [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr, x],
        [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr, y],
        [-sp, cp*sr, cp*cr, z],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _read_chain():
    joints = ET.fromstring(_resource("base_to_flange.urdf")).findall("joint")
    names = [f"joint{i}" for i in range(1, 8)]
    if _CORR["joint_names"] != names or [j.get("name") for j in joints] != names + ["flange_joint"]:
        raise ValueError("Calibration and URDF joint order must match")
    parent = _CAL["base_frame"]
    origins = []
    for i, joint in enumerate(joints):
        if joint.find("parent").get("link") != parent:
            raise ValueError("Disconnected URDF chain")
        parent = joint.find("child").get("link")
        if i < 7:
            axis = _vector(joint.find("axis").get("xyz").split(), 3, "axis")
            if joint.get("type") != "revolute" or axis != (0, 0, 1):
                raise ValueError("This Nero model requires local +Z revolute axes")
        elif joint.get("type") != "fixed" or parent != _CAL["flange_frame"]:
            raise ValueError("Expected fixed flange")
        origin = joint.find("origin")
        xyz = _vector(origin.get("xyz").split(), 3, "xyz")
        rpy = _vector(origin.get("rpy").split(), 3, "rpy")
        origins.append(_origin(xyz, rpy))
    return origins


_ORIGINS = _read_chain()


def base_from_camera(q_rad):
    """Return the 4x4 color-to-base transform using the original joint zero model."""
    q = _vector(q_rad, 7, "q_rad")
    transform = _ORIGINS[0]
    for i, angle in enumerate(q):
        corrected = (angle + math.radians(_CORR["bias_deg"][i])
                     + (angle - _CORR["center_rad"][i]) * _CORR["slope_percent"][i] / 100)
        motion = _origin((0, 0, 0), (0, 0, corrected))
        transform = _mul(_mul(transform, motion), _ORIGINS[i + 1])
    return _mul(transform, _CAL["T_flange_camera"])


def point_to_base(q_rad, xyz_m):
    """Map a 3D point in the color optical frame to base_link, in metres."""
    point = _vector(xyz_m, 3, "xyz_m") + (1.0,)
    return [sum(a*b for a, b in zip(row, point)) for row in base_from_camera(q_rad)[:3]]


def pixel_to_base(q_rad, u, v, z_m):
    """Back-project an original RGB pixel with its color-optical Z in metres."""
    u, v, z = _vector((u, v, z_m), 3, "u, v, z_m")
    camera = _CAL["camera"]
    if not (0 <= u < camera["width"] and 0 <= v < camera["height"] and z > 0):
        raise ValueError("Expected a pixel inside the original color image and positive Z in metres")
    k = camera["K"]
    k1, *other = camera["D"]
    if camera["distortion_model"] != "plumb_bob" or any(other) or k1 < 0:
        raise ValueError("This version supports only the calibrated nonnegative k1 model")
    xd = (u - k[0][2]) / k[0][0]
    yd = (v - k[1][2]) / k[1][1]
    # Solve r_d = r (1 + k1 r^2) for the undistorted radius.
    rd = math.hypot(xd, yd)
    r = rd
    for _ in range(6):
        kr2 = k1 * r * r
        r -= (r * (1 + kr2) - rd) / (1 + 3 * kr2)
    scale = r / rd if rd else 1.0
    return point_to_base(q_rad, (xd * scale * z, yd * scale * z, z))
