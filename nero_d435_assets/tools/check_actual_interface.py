"""Boolean-check the original watertight bracket and Nero gripper solids."""
from pathlib import Path
import json
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation as R
ROOT=Path(__file__).resolve().parents[1]
def main():
    gripper=trimesh.load(ROOT/'meshes/source/robot/agx_gripper/meshes/gripper_base.stl',force='mesh')
    t=np.eye(4);t[:3,:3]=R.from_euler('z',np.pi).as_matrix();t[2,3]=.006003;gripper.apply_transform(t)
    mount=trimesh.load(ROOT/'meshes/visual/nero_d435_mount.stl',force='mesh')
    intersection=trimesh.boolean.intersection([mount,gripper],engine='manifold')
    thickness=float(np.ptp(intersection.vertices[:,2])) if len(intersection.faces) else 0.
    ratio=float(intersection.volume/mount.volume)
    report={'method':'manifold3d boolean intersection of watertight original visual solids in Nero flange frame',
            'intersection_volume_m3':float(intersection.volume),'intersection_faces':len(intersection.faces),
            'bracket_volume_m3':float(mount.volume),'intersection_fraction_of_bracket':ratio,
            'bounds_m':intersection.bounds.tolist() if len(intersection.faces) else None,
            'intersection_thickness_z_m':thickness,
            'status':'PASS_NOMINAL_MATING_PLANE_CONTACT' if thickness<1e-6 and ratio<1e-6 else 'INTERFERENCE_REQUIRES_REVIEW',
            'tolerance_note':'Sub-micrometer sliver at the shared contact plane is treated as STL/float32 numerical residual; no claim of physical fit accuracy.'}
    (ROOT/'validation/actual_mesh_intersection.json').write_text(json.dumps(report,indent=2)+'\n')
    if len(intersection.faces):intersection.export(ROOT/'validation/actual_intersection.stl')
    assert report['status'].startswith('PASS'),report
    print(json.dumps(report,indent=2))
if __name__=='__main__':main()
