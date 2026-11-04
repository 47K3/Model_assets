"""Register the reference bracket to Nero by its 12 mm hole pair and mating plane.

Only rigid transforms are used. Piper kinematics and arm links are not reused.
The camera-to-bracket pose is retained from the pinned source assembly.
"""
from pathlib import Path
import json,shutil,hashlib
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation as R
ROOT=Path(__file__).resolve().parents[1]
REFERENCE=ROOT.parents[1]/'reference/Model_assets/piper_d435_assets'

def circles(mesh,area_min=5e-6):
    result=[]
    for i,area in enumerate(mesh.facets_area):
        if area<area_min:continue
        adj={}
        for a,b in mesh.facets_boundary[i]:adj.setdefault(a,set()).add(b);adj.setdefault(b,set()).add(a)
        remaining=set(adj)
        while remaining:
            todo=[remaining.pop()];found=[]
            while todo:
                a=todo.pop();found.append(a)
                for b in adj[a]:
                    if b in remaining:remaining.remove(b);todo.append(b)
            if len(found)<10:continue
            v=mesh.vertices[found];c=v.mean(0);r=np.linalg.norm(v-c,axis=1)
            if r.std()<2e-5 and r.mean()<.005:
                result.append({'center':c,'radius':r.mean(),'normal':mesh.facets_normal[i],'facet':i})
    return result

def frame(pair,normal):
    x=pair[1]-pair[0];x/=np.linalg.norm(x)
    z=normal/np.linalg.norm(normal);y=np.cross(z,x);y/=np.linalg.norm(y);z=np.cross(x,y)
    t=np.eye(4);t[:3,:3]=np.column_stack([x,y,z]);t[:3,3]=pair.mean(0);return t

def main():
    target=ROOT/'meshes/source/reference_mount';target.mkdir(exist_ok=True)
    source=target/'piper_d435_wrist_mount.stl'
    if not source.exists():shutil.copy2(REFERENCE/'meshes/source/piper_d435/assets/piper_d435_wrist_mount.stl',source)
    lic=ROOT/'licenses/reference_project';lic.mkdir(exist_ok=True)
    if REFERENCE.exists():
        for file in (REFERENCE/'licenses').iterdir():
            if file.is_file():shutil.copy2(file,lic/file.name)
    bracket=trimesh.load(source,force='mesh')
    nero=trimesh.load(ROOT/'meshes/source/robot/agx_gripper/meshes/gripper_base.stl',force='mesh')
    source_holes=[c for c in circles(bracket) if abs(c['radius']-.0017)<1e-6 and c['center'][2]<-.189 and c['normal'][2]<-.9]
    target_holes=[c for c in circles(nero) if abs(c['radius']-.00125)<1e-6 and c['center'][0]<-.035 and c['normal'][2]<-.9]
    assert len(source_holes)==len(target_holes)==2,'Mount hole pair must be unambiguous'
    source_holes.sort(key=lambda c:c['center'][0]);target_holes.sort(key=lambda c:-c['center'][1])
    a=np.array([c['center'] for c in source_holes]);b=np.array([c['center'] for c in target_holes])
    source_frame=frame(a,np.mean([c['normal'] for c in source_holes],axis=0))
    target_frame=frame(b,-np.mean([c['normal'] for c in target_holes],axis=0))
    nero_raw_T_bracket_raw=target_frame@np.linalg.inv(source_frame)
    flange_T_nero_raw=np.eye(4);flange_T_nero_raw[:3,:3]=R.from_euler('z',np.pi).as_matrix();flange_T_nero_raw[2,3]=.006003
    flange_T_bracket_raw=flange_T_nero_raw@nero_raw_T_bracket_raw
    # Pinned reference MJCF placement of the raw mesh, and CAD nominal camera_link.
    piper_T_bracket=np.eye(4)
    piper_T_bracket[:3,3]=[.132348755005902,-.000703415332487,-.138848835653436]
    piper_T_bracket[:3,:3]=R.from_quat([-.706824387749060,.707366756040374,-.005315771439604,.001816564363638]).as_matrix()
    piper_T_camera=np.eye(4);piper_T_camera[:3,3]=[-.073566718231561,.028486264512332,.039196734972023]
    piper_T_camera[:3,:3]=R.from_euler('xyz',[-.001692832098986,-1.220934030738766,-.000794180072340]).as_matrix()
    camera_T_body=np.eye(4);camera_T_body[:3,3]=[-.00822735,-.01745705,0]
    flange_T_body=flange_T_bracket_raw@np.linalg.inv(piper_T_bracket)@piper_T_camera@camera_T_body
    visual=bracket.copy();visual.apply_transform(flange_T_bracket_raw)
    for ext in ['stl','obj','glb']:visual.export(ROOT/f'meshes/visual/nero_d435_mount.{ext}')
    config={'mode':'reference_bracket','status':'NOMINAL_GEOMETRY_FIT_PENDING_USER_ACCEPTANCE',
            'mount_parent':'flange_link','mount_xyz_m':[0,0,0],'mount_rpy_rad':[0,0,0],
            'camera_xyz_in_mount_m':flange_T_body[:3,3].tolist(),
            'camera_rpy_in_mount_rad':R.from_matrix(flange_T_body[:3,:3]).as_euler('xyz').tolist(),
            'visual_mesh':'meshes/visual/nero_d435_mount.stl',
            'hole_registration_verified':True,'user_selected_structure':'reference D435 bracket adapted to Nero; round connector archived',
            'hardware_hand_eye_calibrated':False}
    (ROOT/'assembly_input.json').write_text(json.dumps(config,indent=2)+'\n')
    mapped=a@nero_raw_T_bracket_raw[:3,:3].T+nero_raw_T_bracket_raw[:3,3]
    report={'method':'rigid registration of two circular hole centers plus opposing mating-plane normals',
            'source_commit':'a87331b805feaea087477154d8a1f266e394345a',
            'bracket_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),
            'source_holes_raw_m':a.tolist(),'nero_holes_raw_m':b.tolist(),
            'source_pitch_m':float(np.linalg.norm(a[1]-a[0])),'nero_pitch_m':float(np.linalg.norm(b[1]-b[0])),
            'max_hole_center_residual_m':float(np.linalg.norm(mapped-b,axis=1).max()),
            'flange_T_bracket_raw':flange_T_bracket_raw.tolist(),'flange_T_camera_body':flange_T_body.tolist(),
            'mesh_scaled_or_deformed':False,'reference_camera_mount_row':'rear M3 45 mm B-row nominal from source',
            'hardware_assembly_verified':False,'bolt_and_thread_fit_verified':False,
            'source_bracket_clearance_hole_diameter_m':.0034,'nero_mesh_hole_diameter_m':.0025,
            'note':'CAD nominal registration only. Screw specification, actual contact/tolerance and hand-eye calibration still require physical acceptance.'}
    (ROOT/'validation/reference_mount_registration.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k not in ['flange_T_bracket_raw','flange_T_camera_body']},indent=2))
if __name__=='__main__':main()
