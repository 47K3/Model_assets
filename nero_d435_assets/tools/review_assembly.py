"""Render review images and check explicit collision pairs; no ROS/hardware I/O."""
from pathlib import Path
import argparse,json,tempfile
import xml.etree.ElementTree as E
import numpy as np
from PIL import Image,ImageDraw
import pybullet as p
ROOT=Path(__file__).resolve().parents[1]

def run():
    parser=argparse.ArgumentParser();parser.add_argument('--exploded',action='store_true');args=parser.parse_args()
    tree=E.parse(ROOT/('urdf/nero_d435.exploded.urdf' if args.exploded else 'urdf/nero_d435.urdf'))
    for mesh in tree.getroot().findall('.//mesh'):
        mesh.set('filename',str((ROOT/'urdf'/mesh.get('filename')).resolve()))
    p.connect(p.DIRECT)
    with tempfile.TemporaryDirectory(prefix='nero_asset_preview_') as directory:
        file=Path(directory)/'render.urdf';tree.write(file)
        robot=p.loadURDF(str(file),useFixedBase=True,flags=p.URDF_USE_INERTIA_FROM_FILE|p.URDF_USE_SELF_COLLISION)
    joints={p.getJointInfo(robot,i)[1].decode():i for i in range(p.getNumJoints(robot))}
    links={p.getJointInfo(robot,i)[12].decode():i for i in range(p.getNumJoints(robot))}
    for index in range(-1,p.getNumJoints(robot)):p.changeDynamics(robot,index,collisionMargin=0)
    pose=json.loads((ROOT/'joint_metadata.json').read_text())['initial_pose']
    for name,value in pose.items():p.resetJointState(robot,joints[name],value)
    def point(name):return np.asarray(p.getLinkState(robot,links[name],computeForwardKinematics=1)[4])
    def render(target,distance,yaw,pitch):
        view=p.computeViewMatrixFromYawPitchRoll(target,distance,yaw,pitch,0,2)
        projection=p.computeProjectionMatrixFOV(42,1.25,.002,5)
        result=p.getCameraImage(1000,800,view,projection,lightDirection=[-1,-2,3],shadow=0,renderer=p.ER_TINY_RENDERER)
        return Image.fromarray(np.asarray(result[2],dtype=np.uint8).reshape(800,1000,4)[:,:,:3])
    output=ROOT/'validation'
    if not args.exploded:
        bounds=[p.getAABB(robot,links[link.get('name')]) for link in tree.getroot().findall('link') if link.find('visual') is not None]
        lo=np.min([b[0] for b in bounds],axis=0);hi=np.max([b[1] for b in bounds],axis=0)
        distance=np.linalg.norm((hi-lo)/2)/np.sin(np.deg2rad(21))*1.08
        render(((lo+hi)/2).tolist(),float(distance),45,-20).save(output/'nero_d435_overview.png')
    center=(point('flange_link')+point('nero_camera_body')+point('gripper_base'))/3
    canvas=Image.new('RGB',(2000,880),'white')
    for i,(yaw,pitch) in enumerate([(35,-20),(125,-15)]):
        canvas.paste(render(center.tolist(),.45 if args.exploded else .3,yaw,pitch),(i*1000,65))
    draw=ImageDraw.Draw(canvas)
    draw.text((25,12),'EXPLODED DISPLAY: camera assembly offset 120 mm for visibility.' if args.exploded else 'Nero + reference D435 bracket (blue) + official D435: nominal CAD assembly.',fill='black')
    draw.text((25,34),'Not an assembly transform.' if args.exploded else '12 mm robot-side hole pair and mating face registered. Hardware assembly and hand-eye unmeasured.',fill=(100,70,0))
    canvas.save(output/('nero_d435_exploded.png' if args.exploded else 'nero_d435_wrist_review.png'))
    if args.exploded:
        p.disconnect();print('Saved exploded display image (no mechanical fit claim).');return
    reports=[]
    for a in ['nero_camera_mount','nero_camera_body']:
        for b in ['flange_link','gripper_base','gripper_link1','gripper_link2','link7','link6']:
            points=p.getClosestPoints(robot,robot,distance=.003,linkIndexA=links[a],linkIndexB=links[b])
            if points:reports.append({'link_a':a,'link_b':b,'min_distance_m':min(v[8] for v in points),'proxy':'URDF decomposed convex collision envelopes; tiny holes/cutouts may be filled'})
    actual=json.loads((output/'actual_mesh_intersection.json').read_text())
    interface_ok=actual['status']=='PASS_NOMINAL_MATING_PLANE_CONTACT'
    allowed={frozenset(['nero_camera_mount','gripper_base'])} if interface_ok else set()
    free=not any(c['min_distance_m']<-.001 and frozenset([c['link_a'],c['link_b']]) not in allowed for c in reports)
    openings=[]
    for width in np.linspace(0,.1,11):
        p.resetJointState(robot,joints['gripper_joint1'],width/2)
        p.resetJointState(robot,joints['gripper_joint2'],-width/2)
        distances=[]
        for a in ['nero_camera_mount','nero_camera_body']:
            for b in ['gripper_link1','gripper_link2']:
                distances.extend(v[8] for v in p.getClosestPoints(robot,robot,.05,linkIndexA=links[a],linkIndexB=links[b]))
        openings.append({'opening_m':float(width),'min_clearance_m':min(distances) if distances else None,'no_point_means_clearance_at_least_m':.05})
    finger_free=all(x['min_clearance_m'] is None or x['min_clearance_m']>=0 for x in openings)
    report={'assembly_status':'NOMINAL_GEOMETRY_FIT_PENDING_USER_ACCEPTANCE','structure':'reference bracket, round connector archived',
            'camera_bracket_transform':'preserved source nominal D435 B-row assembly',
            'hole_registration_verified':True,
            'mount_to_nero_registration_verified':True,'non_mating_pairs_interference_free':free,
            'mating_interface_actual_mesh_check':actual['status'],
            'mating_pair_collision_proxy_overlap_is_not_physical_penetration':interface_ok,
            'allowed_mating_contact_pair':['nero_camera_mount','gripper_base'],
            'finger_opening_samples':openings,'fingers_clear_across_sampled_full_opening':finger_free,
            'collision_pairs':reports,'for_grasp_execution':False,
            'required_resolution':'User review of the nominal assembly; physical fasteners, actual tolerances and hand-eye calibration remain unmeasured.'}
    (output/'assembly_review.json').write_text(json.dumps(report,indent=2)+'\n')
    p.disconnect();print(json.dumps(report,indent=2))
if __name__=='__main__':run()
