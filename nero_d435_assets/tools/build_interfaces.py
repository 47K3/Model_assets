"""Generate simulator-specific entry points. All are local preview interfaces."""
from pathlib import Path
from copy import deepcopy
import json,shutil
import xml.etree.ElementTree as E
ROOT=Path(__file__).resolve().parents[1]

def write(path,root):
    E.indent(root,space='  ');E.ElementTree(root).write(path,encoding='utf-8',xml_declaration=True)

def main():
    for d in ['launch','config','isaac_lab','gazebo_classic']:(ROOT/d).mkdir(exist_ok=True)
    u=E.parse(ROOT/'urdf/nero_d435.ros.urdf').getroot()
    classic=deepcopy(u);g=E.SubElement(classic,'gazebo');E.SubElement(g,'static').text='true'
    g=E.SubElement(classic,'gazebo',reference='nero_camera_body')
    sensor=E.SubElement(g,'sensor',name='nero_review_rgbd',type='depth')
    E.SubElement(sensor,'pose').text='.00822735 .03245705 0 0 0 0'
    E.SubElement(sensor,'always_on').text='true';E.SubElement(sensor,'update_rate').text='15'
    camera=E.SubElement(sensor,'camera');E.SubElement(camera,'horizontal_fov').text='1.204277183876'
    image=E.SubElement(camera,'image')
    for k,v in [('width','640'),('height','480'),('format','R8G8B8')]:E.SubElement(image,k).text=v
    clip=E.SubElement(camera,'clip');E.SubElement(clip,'near').text='.05';E.SubElement(clip,'far').text='3'
    plugin=E.SubElement(sensor,'plugin',name='nero_review_camera',filename='libgazebo_ros_camera.so')
    ros=E.SubElement(plugin,'ros');E.SubElement(ros,'namespace').text='/nero_review'
    E.SubElement(plugin,'camera_name').text='wrist_camera';E.SubElement(plugin,'frame_name').text='nero_camera_color_optical_frame'
    write(ROOT/'gazebo_classic/nero_d435.preview.urdf',classic)
    # Exploded view is intentionally offset and carries no assembly/dynamics claim.
    exploded=E.parse(ROOT/'urdf/nero_d435.urdf').getroot()
    exploded.set('name','nero_d435_exploded_display_only')
    exploded.find("joint[@name='nero_camera_mount_joint']/origin").set('xyz','.12 0 0')
    exploded.insert(0,E.Comment('EXPLODED DISPLAY ONLY: mount intentionally moved 120 mm to expose camera; not an assembly transform.'))
    write(ROOT/'urdf/nero_d435.exploded.urdf',exploded)
    srdf=E.Element('robot',name=u.get('name'))
    arm=E.SubElement(srdf,'group',name='arm');E.SubElement(arm,'chain',base_link='base_link',tip_link='gripper_flange')
    fingers=E.SubElement(srdf,'group',name='gripper')
    for name in ['gripper_joint1','gripper_joint2']:E.SubElement(fingers,'joint',name=name)
    home=E.SubElement(srdf,'group_state',name='home',group='arm')
    for index in range(1,8):E.SubElement(home,'joint',name=f'joint{index}',value='0')
    closed=E.SubElement(srdf,'group_state',name='close',group='gripper')
    for name in ['gripper_joint1','gripper_joint2']:E.SubElement(closed,'joint',name=name,value='0')
    for joint in u.findall('joint'):
        E.SubElement(srdf,'disable_collisions',link1=joint.find('parent').get('link'),link2=joint.find('child').get('link'),reason='Adjacent')
    E.SubElement(srdf,'disable_collisions',link1='nero_camera_mount',link2='gripper_base',reason='MountInterface')
    write(ROOT/'config/nero_d435.srdf',srdf)
    # Fixed flange-relative extrinsics for future vision wiring, not calibration.
    from build_bundle import fk
    import numpy as np
    poses=fk(E.parse(ROOT/'urdf/nero_d435.urdf').getroot())
    base=np.linalg.inv(poses['flange_link'])
    report={'source':'generated URDF nominal geometry','hand_eye_validated':False,'units':'meter',
            'transforms':{name:(base@poses[name]).tolist() for name in ['nero_camera_body','nero_camera_link','nero_camera_color_optical_frame','nero_camera_depth_optical_frame','nero_grasp_frame']}}
    (ROOT/'config/camera_extrinsics_nominal.json').write_text(json.dumps(report,indent=2)+'\n')

if __name__=='__main__':main()
