"""Shared pose, lighting scene and camera presets for actual model rendering."""
from pathlib import Path
import json
import numpy as np
import mujoco

ROOT = Path(__file__).resolve().parents[1]
VIEWS = ('overview', 'wrist', 'camera_front')


def load_preview():
    model = mujoco.MjModel.from_xml_path(str(ROOT / 'mujoco/preview_scene.xml'))
    data = mujoco.MjData(model)
    pose = json.loads((ROOT / 'joint_metadata.json').read_text())['initial_pose']
    for name, value in pose.items():
        joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        data.qpos[model.jnt_qposadr[joint]] = value
    mujoco.mj_forward(model, data)
    return model, data


def camera_preset(model, data, name):
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    if name == 'overview':
        # Fit all visible robot meshes, including the official upright home pose.
        minimum, maximum = [], []
        for index in range(model.ngeom):
            if model.geom_group[index] != 2:
                continue
            rotation = data.geom_xmat[index].reshape(3, 3)
            center = data.geom_xpos[index] + rotation @ model.geom_aabb[index, :3]
            half = np.abs(rotation) @ model.geom_aabb[index, 3:]
            minimum.append(center - half)
            maximum.append(center + half)
        lo = np.min(minimum, axis=0)
        hi = np.max(maximum, axis=0)
        camera.lookat[:] = (lo + hi) / 2
        radius = float(np.linalg.norm((hi - lo) / 2))
        camera.distance = radius / np.sin(np.deg2rad(model.vis.global_.fovy / 2)) * 1.08
        camera.azimuth = 135
        camera.elevation = -22
    else:
        body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'nero_camera_body')
        flange = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'flange_link')
        camera.lookat[:] = (data.xpos[body] + data.xpos[flange]) / 2
        camera.distance = .34
        camera.azimuth = 135
        camera.elevation = -20
        if name == 'camera_front':
            # View from the optical front so the D435 lens geometry is visible.
            optical = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'nero_camera_color_optical_frame')
            forward = data.xmat[optical].reshape(3, 3)[:, 2]
            eye = data.xpos[body] + .28 * forward + np.array([0, -.08, .06])
            offset = eye - camera.lookat
            camera.distance = float(np.linalg.norm(offset))
            camera.azimuth = float(np.rad2deg(np.arctan2(offset[1], offset[0])))
            camera.elevation = -float(np.rad2deg(np.arcsin(offset[2] / camera.distance)))
    return camera


def visual_options():
    options = mujoco.MjvOption()
    options.geomgroup[3] = 0  # Hide collision proxies in presentation views.
    options.flags[mujoco.mjtVisFlag.mjVIS_JOINT] = False
    return options
