"""Read-only bundle validation. Static checks require only the Python stdlib.

--physics adds MuJoCo/NumPy/SciPy; --usd adds OpenUSD/NumPy/SciPy.
These validate asset structure and kinematics, not simulator applications or hardware.
"""
from pathlib import Path
import argparse
import ast
import hashlib
import json
import math
import xml.etree.ElementTree as E

ROOT = Path(__file__).resolve().parent


def check(condition, message):
    if not condition:
        raise AssertionError(message)


def metadata(robot):
    links = {link.get('name'): link for link in robot.findall('link')}
    joints = robot.findall('joint')
    children = {j.find('child').get('link'): j for j in joints}
    return links, joints, children


def local_file(path):
    target = path.resolve()
    check(target.is_relative_to(ROOT), f'Outside bundle: {path}')
    check(target.is_file() and not path.is_symlink(), f'Missing file or symlink: {path}')
    return target


def static(skip_hashes=False):
    required = ['README.md', 'VALIDATION.md', 'package.xml', 'CMakeLists.txt', 'preview.png',
                'isaac_sim/nero_d435.usd', 'isaac_sim/nero_d435.usda', 'isaac_sim/model_cfg.py',
                'isaac_lab/model_cfg.py', 'gazebo/model.sdf', 'gazebo/preview.sdf', 'gazebo/world.sdf',
                'mujoco/nero_d435.xml', 'mujoco/scene.xml', 'mujoco/preview_scene.xml',
                'urdf/nero_d435.urdf', 'urdf/nero_d435.ros.urdf', 'joint_metadata.json',
                'asset_manifest.json', 'SHA256SUMS', 'licenses/NERO_MIT_LICENSE.txt',
                'licenses/D435_APACHE_2_LICENSE.txt', 'licenses/reference_project/NOTICE.txt']
    for name in required:
        local_file(ROOT / name)
    manifest = json.loads((ROOT / 'asset_manifest.json').read_text())
    hashed = 0
    if not skip_hashes:
        for line in (ROOT / 'SHA256SUMS').read_text().splitlines():
            digest, name = line.split('  ', 1)
            target = local_file(ROOT / name)
            check(hashlib.sha256(target.read_bytes()).hexdigest() == digest, f'Hash mismatch: {name}')
            hashed += 1
        check(hashed > 0, 'Empty SHA256 inventory')
        for item in manifest['files']:
            target = local_file(ROOT / item['path'])
            check(target.stat().st_size == item['bytes'], f'Manifest size mismatch: {item["path"]}')
            check(hashlib.sha256(target.read_bytes()).hexdigest() == item['sha256'], f'Manifest hash mismatch: {item["path"]}')
    robot = E.parse(ROOT / 'urdf/nero_d435.urdf').getroot()
    links, joints, children = metadata(robot)
    calibration = json.loads(local_file(ROOT / manifest['entries']['camera_calibration']).read_text())
    record = calibration.get('calibration_acceptance')
    check(isinstance(record, dict) and record == manifest.get('calibration_acceptance'),
          'Manifest and calibration acceptance records differ')
    check(record.get('status') == 'accepted' and record.get('basis') == 'user_declaration'
          and record.get('scope') == ['post_rezero', 'hand_eye']
          and record.get('use') == calibration['use'] == 'offline_rgb_localization'
          and record.get('calibration_id') == calibration['calibration_id']
          and calibration.get('post_rezero_verified') is True
          and calibration.get('hand_eye_validated') is True,
          'Invalid calibration acceptance scope or status')
    check(calibration.get('automatic_execution_allowed') is False,
          'Offline calibration cannot authorize automatic execution')
    for key in ('base_frame', 'flange_frame', 'camera_frame'):
        check(calibration[key] in links, f'Unknown calibration frame: {key}')
    source = calibration['provenance']
    check(source['urdf'] == manifest['entries']['ros2'], 'Wrong calibration model')
    if not skip_hashes:
        check(hashlib.sha256(local_file(ROOT / source['urdf']).read_bytes()).hexdigest() == source['urdf_sha256'],
              'Calibration was fitted to a different URDF')
    correction = calibration['joint_compensation']
    check(correction['joint_names'] == [f'joint{i}' for i in range(1, 8)], 'Wrong calibration joint order')
    for key in ('center_rad', 'bias_deg', 'slope_percent'):
        check(len(correction[key]) == 7 and all(map(math.isfinite, correction[key])), f'Invalid {key}')
    camera = calibration['camera']
    for matrix, n in [(camera['K'], 3), (calibration['T_flange_camera'], 4)]:
        check(len(matrix) == n and all(len(row) == n and all(map(math.isfinite, row)) for row in matrix)
              and matrix[-1] == [0] * (n - 1) + [1], f'Invalid {n}x{n} calibration matrix')
    check(len(camera['D']) == 5 and all(map(math.isfinite, camera['D'])), 'Invalid RGB distortion')
    check(len(children) == len(joints) == len(links) - 1, 'Invalid URDF tree')
    check(set(links) - set(children) == {'world'}, 'Wrong URDF root')
    moving = [j for j in joints if j.get('type') != 'fixed']
    check(len(moving) == 9, 'Expected 7 arm joints and 2 physical finger joints')
    check(robot.find("joint[@name='gripper_joint2']/mimic").get('multiplier') == '-1', 'Wrong finger coupling')
    meta = json.loads((ROOT / 'joint_metadata.json').read_text())
    check(meta['default_pose'] == 'nero_home' and all(x == 0 for x in meta['initial_pose'].values()), 'Default is not official Nero home')
    check(len(meta['joints']) == 9, 'Incomplete joint metadata')
    for item in meta['joints']:
        joint = robot.find(f"joint[@name='{item['name']}']")
        check(joint is not None and item['type'] == joint.get('type'), 'Metadata joint mismatch')
        for key, value in joint.find('limit').attrib.items():
            check(math.isclose(item['limits'][key], float(value)), f'Wrong metadata limit: {item["name"]}/{key}')
    for name in ['nero_d435.urdf', 'nero_d435.ros.urdf']:
        other = E.parse(ROOT / 'urdf' / name).getroot()
        check({j.get('name') for j in other.findall('joint')} == {j.get('name') for j in joints}, 'URDF variants disagree')
    references = 0
    for file in [*ROOT.rglob('*.urdf'), *ROOT.rglob('*.sdf'), *ROOT.rglob('*.xml'), ROOT / 'model.config']:
        doc = E.parse(file).getroot()
        for element in doc.iter():
            names = []
            if element.tag == 'mesh':
                names = [element.get(key) for key in ['filename', 'file'] if element.get(key)]
            elif element.tag == 'uri' and element.text:
                names = [element.text]
            elif element.tag == 'include' and element.get('file'):
                names = [element.get('file')]
            for name in names:
                if name.startswith(('package://nero_d435_assets/', 'model://nero_d435_assets/')):
                    target = ROOT / name.split('/', 3)[3]
                elif name == 'model://nero_d435_assets':
                    target = ROOT / 'model.config'
                elif file.parent == ROOT / 'mujoco' and element.tag == 'mesh':
                    target = ROOT / 'meshes/compiled' / name
                else:
                    check('://' not in name and not Path(name).is_absolute(), f'Nonportable resource: {name}')
                    target = file.parent / name
                local_file(target)
                references += 1
    for file in ROOT.rglob('*.obj'):
        check(not any(line.startswith(('mtllib ', 'usemtl ')) for line in file.read_text().splitlines()), f'External OBJ material: {file}')
    for file in ROOT.rglob('*.py'):
        ast.parse(file.read_text(), filename=str(file))
    model = E.parse(ROOT / 'gazebo/model.sdf').getroot().find('model')
    preview = E.parse(ROOT / 'gazebo/preview.sdf').getroot().find('world')
    check(model is not None and preview is not None, 'Gazebo model and runnable preview world required')
    check(preview.find("model[@name='nero_d435']/static").text == 'true', 'Preview robot is not static')
    check(len(model.findall(".//sensor[@type='rgbd_camera']")) == 1, 'Expected one SDF RGB-D sensor')
    check(model.find("joint[@name='world_to_base_link']/parent").text == 'world', 'Base not fixed')
    return robot, {'static': 'PASS', 'hashes': 'SKIPPED_FOR_MAINTENANCE' if skip_hashes else 'PASS',
                   'files_hashed': hashed, 'local_resource_references': references, 'links': len(links),
                   'physical_joints': 9, 'independent_commands': 8, 'default_pose': 'nero_home',
                   'camera_calibration': calibration['calibration_id'],
                   'calibration_acceptance': calibration['calibration_acceptance']['status'],
                   'acceptance_basis': calibration['calibration_acceptance']['basis'],
                   'post_rezero_verified': calibration['post_rezero_verified'],
                   'hand_eye_validated': calibration['hand_eye_validated'],
                   'absolute_accuracy_verified': calibration['absolute_accuracy_verified'],
                   'automatic_execution_allowed': calibration['automatic_execution_allowed'],
                   'publication_status': manifest['publication_status']}


def numerical_helpers():
    import numpy as np
    from scipy.spatial.transform import Rotation as R

    def xyz(element, key='xyz', default='0 0 0'):
        return np.fromstring(element.get(key, default) if element is not None else default, sep=' ')

    def transform(element):
        value = np.eye(4)
        value[:3, 3] = xyz(element)
        value[:3, :3] = R.from_euler('xyz', xyz(element, 'rpy')).as_matrix()
        return value

    def motion(kind, axis, value):
        matrix = np.eye(4)
        if kind == 'prismatic':
            matrix[:3, 3] = axis * value
        elif kind in ['revolute', 'continuous']:
            matrix[:3, :3] = R.from_rotvec(axis * value).as_matrix()
        return matrix

    def urdf_fk(robot, positions=None):
        positions = positions or {}
        links, joints, _ = metadata(robot)
        result = {'world': np.eye(4)}
        pending = list(joints)
        while pending:
            before = len(pending)
            for joint in pending[:]:
                parent = joint.find('parent').get('link')
                child = joint.find('child').get('link')
                if parent not in result:
                    continue
                result[child] = result[parent] @ transform(joint.find('origin')) @ motion(joint.get('type'), xyz(joint.find('axis')), positions.get(joint.get('name'), 0.))
                pending.remove(joint)
            check(len(pending) < before, 'Unresolved URDF tree')
        return result

    return np, R, xyz, transform, motion, urdf_fk


def sample_positions(robot, count=16):
    import numpy as np
    rng = np.random.default_rng(435)
    moving = [j for j in robot.findall('joint') if j.get('type') != 'fixed']
    for index in range(count):
        values = {j.get('name'): float(rng.uniform(float(j.find('limit').get('lower')), float(j.find('limit').get('upper')))) if index else 0. for j in moving}
        values['gripper_joint2'] = -values['gripper_joint1']
        yield values


def physics_checks(robot):
    import mujoco
    np, R, xyz, transform, motion, fk = numerical_helpers()
    model = mujoco.MjModel.from_xml_path(str(ROOT / 'mujoco/nero_d435.xml'))
    for filename in ['scene.xml', 'preview_scene.xml']:
        scene = mujoco.MjModel.from_xml_path(str(ROOT / 'mujoco' / filename))
        check((scene.nq, scene.nv, scene.nu, scene.ncam) == (9, 9, 8, 1), f'Wrong scene dimensions: {filename}')
    check((model.nq, model.nv, model.nu, model.ncam) == (9, 9, 8, 1), 'Wrong MJCF dimensions')
    sdf = E.parse(ROOT / 'gazebo/model.sdf').getroot().find('model')
    entries = [*sdf.findall('link'), *sdf.findall('frame')]
    sdf_joints = {j.findtext('child'): j for j in sdf.findall('joint')}
    maximum, sdf_maximum = 0., 0.
    for positions in sample_positions(robot):
        data = mujoco.MjData(model)
        for name, value in positions.items():
            index = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
            data.qpos[model.jnt_qposadr[index]] = value
        mujoco.mj_forward(model, data)
        expected = fk(robot, positions)
        actual_sdf = {'world': np.eye(4), '__model__': np.eye(4)}
        pending = list(entries)
        while pending:
            before = len(pending)
            for entry in pending[:]:
                pose = entry.find('pose');parent = pose.get('relative_to', '__model__')
                if parent not in actual_sdf:
                    continue
                numbers = np.fromstring(pose.text, sep=' ')
                local = np.eye(4);local[:3, 3] = numbers[:3];local[:3, :3] = R.from_euler('xyz', numbers[3:]).as_matrix()
                joint = sdf_joints.get(entry.get('name'))
                if joint is not None and joint.get('type') != 'fixed':
                    local = local @ motion(joint.get('type'), np.fromstring(joint.findtext('axis/xyz'), sep=' '), positions[joint.get('name')])
                actual_sdf[entry.get('name')] = actual_sdf[parent] @ local
                pending.remove(entry)
            check(len(pending) < before, 'Unresolved SDF pose graph')
        for index in range(1, model.nbody):
            name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, index)
            actual = np.eye(4);actual[:3, 3] = data.xpos[index];actual[:3, :3] = data.xmat[index].reshape(3, 3)
            error = float(np.abs(expected[name] - actual).max());maximum = max(maximum, error)
            check(error < 1e-10, f'URDF/MJCF FK mismatch: {name}')
            error = float(np.abs(expected[name] - actual_sdf[name]).max());sdf_maximum = max(sdf_maximum, error)
            check(error < 1e-10, f'URDF/SDF FK mismatch: {name}')
    for index in range(1, model.nbody):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, index)
        inertia = robot.find(f"link[@name='{name}']/inertial")
        if inertia is None:
            continue
        check(abs(float(inertia.find('mass').get('value')) - model.body_mass[index]) < 1e-10, f'Mass mismatch: {name}')
        np.testing.assert_allclose(xyz(inertia.find('origin')), model.body_ipos[index], atol=1e-10)
        check(abs(float(sdf.find(f"link[@name='{name}']/inertial/mass").text) - model.body_mass[index]) < 1e-10, f'SDF mass mismatch: {name}')
    data = mujoco.MjData(model);mujoco.mj_resetDataKeyframe(model, data, 0)
    check(np.all(data.qpos == 0) and np.all(data.ctrl == 0), 'Home key is not zero')
    for _ in range(200):
        mujoco.mj_step(model, data)
    check(np.isfinite(data.qpos).all(), 'Nonfinite short dynamics run')
    return {'physics': 'PASS', 'urdf_mjcf_sdf_fk_samples': 16, 'urdf_mjcf_max_error': maximum,
            'urdf_sdf_max_error': sdf_maximum, 'mujoco_nq_nv_nu_ncam': [9, 9, 8, 1],
            'mass_and_com_checked': True, 'mujoco_short_steps_finite': 200}


def usd_checks(robot):
    from pxr import Usd, UsdGeom, UsdPhysics
    np, R, xyz, transform, motion, fk = numerical_helpers()
    stage = Usd.Stage.Open(str(ROOT / 'isaac_sim/nero_d435.usd'))
    check(stage is not None and stage.GetDefaultPrim().GetName() == 'nero_d435', 'USD default prim')
    check(UsdGeom.GetStageMetersPerUnit(stage) == 1. and UsdGeom.GetStageUpAxis(stage) == 'Z', 'USD units/up axis')
    check(not stage.GetRootLayer().GetExternalReferences() and not stage.GetRootLayer().subLayerPaths, 'USD external layers')
    zero = fk(robot);cache = UsdGeom.XformCache();error_max = 0.;bodies = {};joints = []
    for prim in stage.Traverse():
        name = prim.GetName()
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            bodies[name] = prim
        if name in zero and prim.IsA(UsdGeom.Xform):
            error = float(np.abs(np.asarray(cache.GetLocalToWorldTransform(prim)).T - zero[name]).max())
            error_max = max(error_max, error);check(error < 2e-7, f'USD zero transform: {name}')
        if prim.IsA(UsdPhysics.Joint):
            joint = UsdPhysics.Joint(prim);frames = []
            for n in [0, 1]:
                targets = (joint.GetBody0Rel() if n == 0 else joint.GetBody1Rel()).GetTargets()
                check(all(stage.GetPrimAtPath(path) for path in targets), f'USD dangling relation: {name}')
                body_name = stage.GetPrimAtPath(targets[0]).GetName() if targets else 'world'
                position = (joint.GetLocalPos0Attr() if n == 0 else joint.GetLocalPos1Attr()).Get()
                rotation = (joint.GetLocalRot0Attr() if n == 0 else joint.GetLocalRot1Attr()).Get()
                local = np.eye(4);local[:3, 3] = position;local[:3, :3] = R.from_quat([*rotation.GetImaginary(), rotation.GetReal()]).as_matrix()
                frames.append((body_name, local))
            joints.append((joint, frames))
    maximum = 0.
    for positions in sample_positions(robot):
        actual = {'world': np.eye(4)};pending = list(joints)
        while pending:
            before = len(pending)
            for joint, frames in pending[:]:
                (parent, p0), (child, p1) = frames
                if parent not in actual:
                    continue
                kind = 'prismatic' if joint.GetPrim().IsA(UsdPhysics.PrismaticJoint) else 'revolute' if joint.GetPrim().IsA(UsdPhysics.RevoluteJoint) else 'fixed'
                name = joint.GetPrim().GetName()
                axis_name = (UsdPhysics.PrismaticJoint(joint) if kind == 'prismatic' else UsdPhysics.RevoluteJoint(joint)).GetAxisAttr().Get() if kind != 'fixed' else 'Z'
                axis = np.eye(3)['XYZ'.index(axis_name)]
                actual[child] = actual[parent] @ p0 @ motion(kind, axis, positions.get(name, 0.)) @ np.linalg.inv(p1)
                pending.remove((joint, frames))
            check(len(pending) < before, 'Unresolved USD joint graph')
        expected = fk(robot, positions)
        for name, prim in bodies.items():
            error = float(np.abs(actual[name] - expected[name]).max());maximum = max(maximum, error)
            check(error < 5e-7, f'USD joint FK mismatch: {name}')
            inertia = robot.find(f"link[@name='{name}']/inertial")
            check(abs(float(UsdPhysics.MassAPI(prim).GetMassAttr().Get()) - float(inertia.find('mass').get('value'))) < 2e-7, f'USD mass mismatch: {name}')
    cameras = [p for p in stage.Traverse() if p.IsA(UsdGeom.Camera)]
    check(len(cameras) == 1, 'Expected one USD camera prim')
    return {'usd': 'PASS', 'usd_zero_pose_max_error': error_max, 'usd_joint_fk_samples': 16,
            'usd_joint_fk_max_error': maximum, 'usd_rigid_bodies': len(bodies),
            'usd_camera_prims': len(cameras), 'isaac_sim_runtime': 'NOT_TESTED'}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--physics', action='store_true')
    parser.add_argument('--usd', action='store_true')
    parser.add_argument('--skip-hashes', action='store_true', help='Maintenance only; final acceptance must check hashes')
    parser.add_argument('--report', type=Path, help='Optional output; default validation is read-only')
    args = parser.parse_args()
    robot, report = static(args.skip_hashes)
    if args.physics:
        report.update(physics_checks(robot))
    if args.usd:
        report.update(usd_checks(robot))
    output = json.dumps(report, indent=2)
    if args.report:
        args.report.write_text(output + '\n')
    print(output)


if __name__ == '__main__':
    main()
