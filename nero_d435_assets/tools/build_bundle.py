"""Build local Nero + reference bracket review models without robot I/O."""
from pathlib import Path
from copy import deepcopy
import hashlib,json,shutil,sys
import xml.etree.ElementTree as E
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation as R

ROOT=Path(__file__).resolve().parents[1]
LAB=ROOT.parents[1]
PREVIOUS=LAB/'my_nero_ws/src/my_nero_description'
PACKAGE='nero_d435_assets'

def vec(v):return ' '.join(f'{float(x):.14g}' for x in v)
def xyz(e,key='xyz',default='0 0 0'):
    return np.fromstring(e.get(key,default) if e is not None else default,sep=' ')
def transform(e):
    t=np.eye(4);t[:3,3]=xyz(e);t[:3,:3]=R.from_euler('xyz',xyz(e,'rpy')).as_matrix();return t
def pose(t):return vec(np.r_[t[:3,3],R.from_matrix(t[:3,:3]).as_euler('xyz')])
def origin(e,position=(0,0,0),rpy=(0,0,0)):
    return E.SubElement(e,'origin',xyz=vec(position),rpy=vec(rpy))
def write(path,root):
    E.indent(root,space='  ');E.ElementTree(root).write(path,encoding='utf-8',xml_declaration=True)
def quat(t):return vec(np.roll(R.from_matrix(t[:3,:3]).as_quat(),1))
def resource(filename):
    if filename.startswith(f'package://{PACKAGE}/'):return ROOT/filename.split('/',3)[3]
    return (ROOT/'urdf'/filename).resolve()
def metadata(u):
    links={l.get('name'):l for l in u.findall('link')}
    joints=u.findall('joint');children={j.find('child').get('link'):j for j in joints}
    return links,joints,children
def fk(u,q=None):
    q=q or {};links,joints,_=metadata(u);result={'world':np.eye(4)}
    while len(result)<len(links):
        old=len(result)
        for j in joints:
            parent=j.find('parent').get('link');child=j.find('child').get('link')
            if parent not in result or child in result:continue
            t=transform(j.find('origin'));motion=np.eye(4);value=q.get(j.get('name'),0)
            if j.get('type')=='prismatic':motion[:3,3]=xyz(j.find('axis'))*value
            elif j.get('type') in ['revolute','continuous']:motion[:3,:3]=R.from_rotvec(xyz(j.find('axis'))*value).as_matrix()
            result[child]=result[parent]@t@motion
        if len(result)==old:raise ValueError('URDF is not a tree rooted at world')
    return result

def canonical():
    # Copy all official assets and licenses; no external absolute dependencies.
    for name in ['robot','d435']:
        if not (ROOT/f'meshes/source/{name}').exists():
            shutil.copytree(PREVIOUS/f'meshes/{name}',ROOT/f'meshes/source/{name}')
    for name in ['NERO_MIT_LICENSE.txt','D435_APACHE_2_LICENSE.txt','official_d435.urdf.xacro']:
        destination=ROOT/('licenses' if 'LICENSE' in name else 'provenance')/name
        if not destination.exists():shutil.copy2(PREVIOUS/'provenance'/name,destination)
    template=ROOT/'provenance/nero_with_camera_template.source'
    if not template.exists():shutil.copy2(PREVIOUS/'urdf/my_nero.urdf',template)
    src=E.parse(template).getroot()
    src.set('name','nero_d435_review')
    # Original physical robot kept intact. Only the old approximate camera mount
    # and body placement are replaced. No existing workspace is overwritten.
    for element in list(src):
        if element.tag=='link' and element.get('name')=='nero_camera_mount':src.remove(element)
        elif element.tag=='joint' and element.get('name') in ['nero_camera_mount_joint','nero_camera_body_joint']:src.remove(element)
    for mesh in src.findall('.//mesh'):
        old=mesh.get('filename').removeprefix('package://my_nero_description/')
        if old.startswith('meshes/robot/'):relative='meshes/source/robot/'+old.removeprefix('meshes/robot/')
        elif old.startswith('meshes/d435/'):relative='meshes/source/d435/'+old.removeprefix('meshes/d435/')
        else:raise ValueError(f'Unexpected old mount dependency {old}')
        if relative.endswith('.dae'):
            # Preserve original DAE, use official matching STL for portable visuals.
            if '/dae/' in relative:relative=relative.replace('/dae/','/').removesuffix('.dae')+'.stl'
            else:raise ValueError(relative)
        mesh.set('filename','../'+relative)
    mount=E.SubElement(src,'link',name='nero_camera_mount')
    inputs=json.loads((ROOT/'assembly_input.json').read_text())
    # Preserve the holes/cutouts around the bracket mating face in every engine.
    if inputs.get('gripper_base_collision_meshes'):
        gripper=src.find("link[@name='gripper_base']")
        original=deepcopy(gripper.find('collision'))
        for element in gripper.findall('collision'):gripper.remove(element)
        for n,path in enumerate(inputs['gripper_base_collision_meshes']):
            element=deepcopy(original);element.set('name',f'gripper_base_convex_{n:02d}')
            element.find('geometry/mesh').set('filename','../'+path);gripper.append(element)
    v=E.SubElement(mount,'visual');origin(v)
    E.SubElement(E.SubElement(v,'geometry'),'mesh',filename='../'+inputs['visual_mesh'])
    E.SubElement(E.SubElement(v,'material',name='reference_bracket'),'color',rgba='.22 .48 .85 1')
    for n,path in enumerate(inputs['collision_meshes']):
        c=E.SubElement(mount,'collision',name=f'reference_mount_convex_{n:02d}');origin(c)
        E.SubElement(E.SubElement(c,'geometry'),'mesh',filename='../'+path)
    native=trimesh.load(ROOT/inputs['visual_mesh'],force='mesh')
    # Density assumption only; native file has no trustworthy material/mass data.
    density=2700.;mass=density*native.volume
    inertial=E.SubElement(mount,'inertial');origin(inertial,native.center_mass)
    E.SubElement(inertial,'mass',value=str(mass));I=native.moment_inertia*density
    E.SubElement(inertial,'inertia',**{k:str(I[a,b]) for k,a,b in [('ixx',0,0),('iyy',1,1),('izz',2,2),('ixy',0,1),('ixz',0,2),('iyz',1,2)]})
    config={
        'status':'NOMINAL_GEOMETRY_FIT_PENDING_USER_ACCEPTANCE',
        'structure':'reference bracket rigidly registered to Nero 12 mm hole pair and mating plane',
        'source_units':'meter',
        'mount_parent':'flange_link',
        'mount_xyz_m':[0,0,.012],
        'mount_rpy_rad':[-np.pi/2,0,0],
        'mount_hole_pitch_m':.012,
        'd435_rear_mount':'M3 pair, 45 mm pitch, official drawing',
        'hole_registration_verified':True,
        'camera_mount_to_robot_verified':'nominal CAD hole and face alignment; hardware unverified',
        'mechanical_interference_free':'see validation/assembly_review.json',
        'for_grasp_execution':False,
        'mount_mass_kg':mass,
        'mount_density_assumption_kg_m3':density,
        'camera_mass_assumption_kg':.072,
        'assembly_note':'User selected reference D435 bracket; supplied round connector archived separately. Geometry nominal only; hardware hand-eye and screw fit unverified.'
    }
    config['mount_xyz_m']=inputs['mount_xyz_m'];config['mount_rpy_rad']=inputs['mount_rpy_rad']
    config['mount_parent']=inputs['mount_parent']
    config['camera_xyz_in_mount_m']=inputs['camera_xyz_in_mount_m']
    config['camera_rpy_in_mount_rad']=inputs['camera_rpy_in_mount_rad']
    j=E.SubElement(src,'joint',name='nero_camera_mount_joint',type='fixed')
    E.SubElement(j,'parent',link=config['mount_parent']);E.SubElement(j,'child',link='nero_camera_mount')
    origin(j,config['mount_xyz_m'],config['mount_rpy_rad'])
    j=E.SubElement(src,'joint',name='nero_camera_body_joint',type='fixed')
    E.SubElement(j,'parent',link='nero_camera_mount');E.SubElement(j,'child',link='nero_camera_body')
    origin(j,config['camera_xyz_in_mount_m'],config['camera_rpy_in_mount_rad'])
    # Portable URDF mimics the second physical finger; no virtual extra DOF.
    finger=src.find("joint[@name='gripper_joint2']")
    E.SubElement(finger,'mimic',joint='gripper_joint1',multiplier='-1',offset='0')
    src.insert(0,E.Comment('LOCAL REVIEW: reference bracket fitted to Nero by 12 mm hole pair and mating plane. Hardware assembly, screw fit and hand-eye calibration not measured.'))
    write(ROOT/'urdf/nero_d435.urdf',src)
    ros=deepcopy(src)
    for mesh in ros.findall('.//mesh'):
        mesh.set('filename',f'package://{PACKAGE}/'+mesh.get('filename').removeprefix('../'))
    write(ROOT/'urdf/nero_d435.ros.urdf',ros)
    (ROOT/'assembly_config.json').write_text(json.dumps(config,ensure_ascii=False,indent=2)+'\n')
    return src

def mesh_assets(u):
    result={}
    for mesh in u.findall('.//mesh'):
        file=resource(mesh.get('filename'))
        if file in result:continue
        m=trimesh.load(file,force='mesh')
        if 'scale' in mesh.attrib:m.apply_scale(xyz(mesh,'scale'))
        name=file.stem+'_'+hashlib.sha256(str(file.relative_to(ROOT)).encode()).hexdigest()[:8]
        obj=ROOT/f'meshes/compiled/{name}.obj';obj.parent.mkdir(exist_ok=True)
        m.export(obj,include_color=False,include_texture=False)
        result[file]=(name,obj,m)
    return result

def build_mjcf(u,assets):
    root=E.Element('mujoco',model='nero_d435_review')
    E.SubElement(root,'compiler',angle='radian',meshdir='../meshes/compiled',fusestatic='false',inertiafromgeom='false')
    E.SubElement(root,'option',timestep='.001',integrator='implicitfast',gravity='0 0 -9.81')
    E.SubElement(root,'visual').append(E.Element('global',offwidth='1200',offheight='900'))
    default=E.SubElement(root,'default')
    E.SubElement(default,'joint',damping='1',armature='.01')
    E.SubElement(default,'geom',friction='1 .01 .001',solref='.01 1',solimp='.95 .99 .001')
    asset=E.SubElement(root,'asset')
    for name,obj,_ in assets.values():E.SubElement(asset,'mesh',name=name,file=obj.name)
    world=E.SubElement(root,'worldbody');links,joints,children=metadata(u);bodies={'world':world}
    pending=list(joints)
    while pending:
        before=len(pending)
        for j in pending[:]:
            parent=j.find('parent').get('link');child=j.find('child').get('link')
            if parent not in bodies:continue
            t=transform(j.find('origin'))
            body=E.SubElement(bodies[parent],'body',name=child,pos=vec(t[:3,3]),quat=quat(t));bodies[child]=body
            link=links[child];it=link.find('inertial')
            if it is not None:
                mass=it.find('mass').get('value');ie=it.find('inertia')
                I=np.array([[float(ie.get('ixx')),float(ie.get('ixy')),float(ie.get('ixz'))],
                            [float(ie.get('ixy')),float(ie.get('iyy')),float(ie.get('iyz'))],
                            [float(ie.get('ixz')),float(ie.get('iyz')),float(ie.get('izz'))]])
                ti=transform(it.find('origin'));I=ti[:3,:3]@I@ti[:3,:3].T
                E.SubElement(body,'inertial',mass=mass,pos=vec(ti[:3,3]),fullinertia=vec([I[0,0],I[1,1],I[2,2],I[0,1],I[0,2],I[1,2]]))
            if j.get('type')!='fixed':
                limit=j.find('limit')
                E.SubElement(body,'joint',name=j.get('name'),type='slide' if j.get('type')=='prismatic' else 'hinge',
                             axis=j.find('axis').get('xyz'),range=f"{limit.get('lower')} {limit.get('upper')}",
                             damping='2' if j.get('type')=='prismatic' else '1')
            for kind in ['visual','collision']:
                for n,g in enumerate(link.findall(kind)):
                    tg=transform(g.find('origin'));geometry=g.find('geometry');attributes={
                        'name':f'{child}_{kind}_{n}','pos':vec(tg[:3,3]),'quat':quat(tg),
                        'group':'2' if kind=='visual' else '3',
                        'contype':'0' if kind=='visual' else '1','conaffinity':'0' if kind=='visual' else '1',
                        'rgba':g.find('material/color').get('rgba') if g.find('material/color') is not None else '.65 .67 .7 1'}
                    if kind=='collision':attributes['rgba']='.8 .2 .15 .25'
                    if geometry.find('mesh') is not None:
                        attributes.update(type='mesh',mesh=assets[resource(geometry.find('mesh').get('filename'))][0])
                    elif geometry.find('box') is not None:attributes.update(type='box',size=vec(xyz(geometry.find('box'),'size')/2))
                    else:raise ValueError(E.tostring(geometry))
                    E.SubElement(body,'geom',**attributes)
            if child=='nero_camera_color_optical_frame':
                # MuJoCo looks along -Z, with +Y up; ROS optical +Z forward, +Y down.
                E.SubElement(body,'camera',name='nero_wrist_rgb',quat='0 1 0 0',fovy='42',resolution='640 480')
            pending.remove(j)
        if len(pending)==before:raise ValueError('Unresolved MJCF tree')
    eq=E.SubElement(root,'equality');E.SubElement(eq,'joint',joint1='gripper_joint2',joint2='gripper_joint1',polycoef='0 -1 0 0 0')
    actuators=E.SubElement(root,'actuator')
    moving=[j for j in joints if j.get('type')!='fixed']
    for j in moving:
        if j.get('name')=='gripper_joint2':continue
        finger=j.get('type')=='prismatic';limit=j.find('limit');effort=limit.get('effort')
        E.SubElement(actuators,'position',name=j.get('name')+'_position',joint=j.get('name'),
                     kp='800' if finger else '200',kv='20' if finger else '15',ctrllimited='true',
                     ctrlrange=limit.get('lower')+' '+limit.get('upper'),forcelimited='true',forcerange=f'-{effort} {effort}')
    key=E.SubElement(root,'keyframe')
    initial=json.loads((ROOT/'joint_metadata.json').read_text())['initial_pose']
    E.SubElement(key,'key',name='home',qpos=vec([initial[j.get('name')] for j in moving]),ctrl=vec([initial[j.get('name')] for j in moving if j.get('name')!='gripper_joint2']))
    E.SubElement(key,'key',name='home_open',qpos=vec([.03 if j.get('name')=='gripper_joint1' else -.03 if j.get('name')=='gripper_joint2' else 0 for j in moving]),ctrl=vec([.03 if j.get('type')=='prismatic' else 0 for j in moving if j.get('name')!='gripper_joint2']))
    write(ROOT/'mujoco/nero_d435.xml',root)
    scene=E.Element('mujoco',model='nero_d435_review_scene');E.SubElement(scene,'include',file='nero_d435.xml')
    world=E.SubElement(scene,'worldbody');E.SubElement(world,'light',pos='0 -1 2',dir='0 0 -1',diffuse='.8 .8 .8')
    E.SubElement(world,'geom',name='floor',type='plane',size='2 2 .1',rgba='.88 .88 .9 1')
    write(ROOT/'mujoco/scene.xml',scene)

def build_sdf(u):
    root=E.Element('sdf',version='1.9');model=E.SubElement(root,'model',name='nero_d435',canonical_link='base_link')
    E.SubElement(model,'static').text='false';E.SubElement(model,'self_collide').text='false'
    links,joints,children=metadata(u)
    for name,link in links.items():
        if name=='world':continue
        sl=E.SubElement(model,'link',name=name);j=children[name]
        parent=j.find('parent').get('link')
        E.SubElement(sl,'pose',relative_to='__model__' if parent=='world' else parent).text=pose(transform(j.find('origin')))
        inertial=link.find('inertial')
        if inertial is not None:
            it=E.SubElement(sl,'inertial');E.SubElement(it,'pose').text=pose(transform(inertial.find('origin')))
            E.SubElement(it,'mass').text=inertial.find('mass').get('value');tensor=E.SubElement(it,'inertia')
            for k,v in inertial.find('inertia').attrib.items():E.SubElement(tensor,k).text=v
        else:
            # Zero-mass fixed sensor frames are represented as SDF frames below.
            pass
        for kind in ['visual','collision']:
            for i,g in enumerate(link.findall(kind)):
                sg=E.SubElement(sl,kind,name=f'{name}_{kind}_{i}')
                E.SubElement(sg,'pose').text=pose(transform(g.find('origin')));geo=E.SubElement(sg,'geometry');ug=g.find('geometry')
                if ug.find('mesh') is not None:
                    mg=E.SubElement(geo,'mesh');file=resource(ug.find('mesh').get('filename'))
                    E.SubElement(mg,'uri').text=f'model://{PACKAGE}/'+str(file.relative_to(ROOT))
                elif ug.find('box') is not None:E.SubElement(E.SubElement(geo,'box'),'size').text=ug.find('box').get('size')
                else:raise ValueError(E.tostring(ug))
                color=g.find('material/color')
                if kind=='visual':
                    mat=E.SubElement(sg,'material')
                    for k in ['ambient','diffuse']:E.SubElement(mat,k).text=color.get('rgba') if color is not None else '.65 .67 .7 1'
        if name=='nero_camera_body':
            sensor=E.SubElement(sl,'sensor',name='nero_wrist_rgbd',type='rgbd_camera')
            # SDF camera +X forward, -Y right, +Z up, matching camera body axes.
            E.SubElement(sensor,'pose').text=vec([.00822735,.03245705,0,0,0,0])
            E.SubElement(sensor,'always_on').text='true';E.SubElement(sensor,'update_rate').text='30'
            E.SubElement(sensor,'topic').text='nero/wrist_camera'
            camera=E.SubElement(sensor,'camera');E.SubElement(camera,'horizontal_fov').text=str(np.deg2rad(69))
            image=E.SubElement(camera,'image')
            for k,v in [('width','640'),('height','480'),('format','R8G8B8')]:E.SubElement(image,k).text=v
            clip=E.SubElement(camera,'clip');E.SubElement(clip,'near').text='.05';E.SubElement(clip,'far').text='3'
    # SDF frame-only links must not receive fake inertia. Turn them into frames,
    # with every relative_to / attachment still pointing at the same name.
    for sl in model.findall('link')[:]:
        if links[sl.get('name')].find('inertial') is None:
            name=sl.get('name');j=children[name];parent=j.find('parent').get('link')
            frame=E.SubElement(model,'frame',name=name,attached_to=parent)
            frame.append(deepcopy(sl.find('pose')));model.remove(sl)
    frame_names={f.get('name') for f in model.findall('frame')}
    for j in joints:
        child=j.find('child').get('link');parent=j.find('parent').get('link')
        if child in frame_names:continue
        sj=E.SubElement(model,'joint',name=j.get('name'),type=j.get('type'))
        E.SubElement(sj,'parent').text=parent;E.SubElement(sj,'child').text=child
        # Pose defaults to the child link frame, as required by SDFormat.
        if j.get('type')!='fixed':
            axis=E.SubElement(sj,'axis');E.SubElement(axis,'xyz').text=j.find('axis').get('xyz');limit=E.SubElement(axis,'limit')
            for key,value in j.find('limit').attrib.items():E.SubElement(limit,key).text=value
            dyn=E.SubElement(axis,'dynamics');E.SubElement(dyn,'damping').text='1'
    write(ROOT/'gazebo/model.sdf',root)
    cfg=E.Element('model');E.SubElement(cfg,'name').text='Nero D435 review draft';E.SubElement(cfg,'version').text=E.parse(ROOT/'package.xml').getroot().findtext('version')
    E.SubElement(cfg,'sdf',version='1.9').text='gazebo/model.sdf';E.SubElement(cfg,'description').text='Reference bracket registered to Nero by hole pair and mating face; pending user acceptance.'
    write(ROOT/'model.config',cfg)
    def preview_world(name):
        document=E.Element('sdf',version='1.9');world=E.SubElement(document,'world',name=name)
        E.SubElement(world,'gravity').text='0 0 -9.81'
        physics=E.SubElement(world,'physics',name='default',type='ignored')
        E.SubElement(physics,'max_step_size').text='.001';E.SubElement(physics,'real_time_factor').text='1'
        for file,plugin_name in [('gz-sim-physics-system','gz::sim::systems::Physics'),('gz-sim-user-commands-system','gz::sim::systems::UserCommands'),('gz-sim-scene-broadcaster-system','gz::sim::systems::SceneBroadcaster'),('gz-sim-sensors-system','gz::sim::systems::Sensors')]:
            plugin=E.SubElement(world,'plugin',filename=file,name=plugin_name)
            if 'Sensors' in plugin_name:E.SubElement(plugin,'render_engine').text='ogre2'
        scene=E.SubElement(world,'scene');E.SubElement(scene,'ambient').text='.5 .5 .5 1';E.SubElement(scene,'background').text='.75 .8 .85 1'
        light=E.SubElement(world,'light',name='sun',type='directional')
        for key,value in [('pose','0 0 10 0 0 0'),('diffuse','.8 .8 .8 1'),('specular','.2 .2 .2 1'),('direction','-.3 .2 -1'),('cast_shadows','true')]:E.SubElement(light,key).text=value
        ground=E.SubElement(world,'model',name='ground');E.SubElement(ground,'static').text='true';link=E.SubElement(ground,'link',name='ground')
        for kind in ['visual','collision']:
            item=E.SubElement(link,kind,name='ground');plane=E.SubElement(E.SubElement(item,'geometry'),'plane')
            E.SubElement(plane,'normal').text='0 0 1';E.SubElement(plane,'size').text='10 10'
        return document,world
    preview,world=preview_world('nero_d435_preview')
    static_model=deepcopy(model);static_model.find('static').text='true';world.append(static_model)
    write(ROOT/'gazebo/preview.sdf',preview)
    dynamic,world=preview_world('nero_d435_world')
    include=E.SubElement(world,'include');E.SubElement(include,'uri').text=f'model://{PACKAGE}'
    write(ROOT/'gazebo/world.sdf',dynamic)

def build_usd(u,assets):
    from pxr import Usd,UsdGeom,UsdPhysics,Gf,Sdf
    stage=Usd.Stage.CreateNew(str(ROOT/'isaac_sim/nero_d435.usda'))
    UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z);UsdGeom.SetStageMetersPerUnit(stage,1)
    root=UsdGeom.Xform.Define(stage,'/nero_d435');stage.SetDefaultPrim(root.GetPrim())
    root.GetPrim().SetCustomDataByKey('assemblyStatus','NOMINAL_GEOMETRY_FIT_PENDING_USER_ACCEPTANCE')
    root.GetPrim().SetCustomDataByKey('mechanicalFitVerified',False)
    root.GetPrim().SetCustomDataByKey('geometryRegistrationVerified',True)
    root.GetPrim().SetCustomDataByKey('gripperControl','command q2=-q1; USD has two independent slider joints')
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    UsdPhysics.Scene.Define(stage,'/physicsScene').CreateGravityMagnitudeAttr(9.81)
    links,joints,children=metadata(u);zero=fk(u);paths={};physical={n for n,l in links.items() if l.find('inertial') is not None}
    def qf(matrix):
        q=R.from_matrix(matrix).as_quat();return Gf.Quatf(float(q[3]),Gf.Vec3f(*map(float,q[:3])))
    def setpose(xform,t):
        xform.AddTranslateOp().Set(Gf.Vec3d(*map(float,t[:3,3])))
        q=R.from_matrix(t[:3,:3]).as_quat();xform.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(float(q[3]),Gf.Vec3d(*map(float,q[:3]))))
    pending=[n for n in links if n!='world']
    while pending:
        before=len(pending)
        for name in pending[:]:
            j=children[name];parent=j.find('parent').get('link')
            if name in physical:
                path=f'/nero_d435/links/{name}';t=zero[name]
            else:
                if parent not in paths:continue
                path=paths[parent]+'/'+name;t=transform(j.find('origin'))
            xf=UsdGeom.Xform.Define(stage,path);setpose(xf,t);paths[name]=path
            link=links[name]
            if name in physical:
                UsdPhysics.RigidBodyAPI.Apply(xf.GetPrim());mass=UsdPhysics.MassAPI.Apply(xf.GetPrim())
                it=link.find('inertial');mass.CreateMassAttr(float(it.find('mass').get('value')))
                ti=transform(it.find('origin'));mass.CreateCenterOfMassAttr(Gf.Vec3f(*map(float,ti[:3,3])))
                ie=it.find('inertia');I=np.array([[float(ie.get('ixx')),float(ie.get('ixy')),float(ie.get('ixz'))],[float(ie.get('ixy')),float(ie.get('iyy')),float(ie.get('iyz'))],[float(ie.get('ixz')),float(ie.get('iyz')),float(ie.get('izz'))]])
                I=ti[:3,:3]@I@ti[:3,:3].T;values,axes=np.linalg.eigh(I)
                if np.linalg.det(axes)<0:axes[:,0]*=-1
                mass.CreateDiagonalInertiaAttr(Gf.Vec3f(*map(float,values)));mass.CreatePrincipalAxesAttr(qf(axes))
            for kind in ['visual','collision']:
                for i,g in enumerate(link.findall(kind)):
                    geom=g.find('geometry');gp=path+f'/{kind}_{i}';tg=transform(g.find('origin'))
                    if geom.find('mesh') is not None:
                        m=assets[resource(geom.find('mesh').get('filename'))][2]
                        obj=UsdGeom.Mesh.Define(stage,gp);obj.CreatePointsAttr([Gf.Vec3f(*map(float,v)) for v in m.vertices])
                        obj.CreateFaceVertexCountsAttr([3]*len(m.faces));obj.CreateFaceVertexIndicesAttr(m.faces.reshape(-1).tolist())
                        obj.CreateSubdivisionSchemeAttr('none');obj.CreateDoubleSidedAttr(True)
                    else:
                        obj=UsdGeom.Cube.Define(stage,gp);obj.CreateSizeAttr(1.)
                    setpose(UsdGeom.Xformable(obj),tg)
                    if geom.find('box') is not None:UsdGeom.Xformable(obj).AddScaleOp().Set(Gf.Vec3f(*map(float,xyz(geom.find('box'),'size'))))
                    if kind=='collision':
                        UsdGeom.Imageable(obj).CreatePurposeAttr('guide');UsdPhysics.CollisionAPI.Apply(obj.GetPrim())
                        if geom.find('mesh') is not None:UsdPhysics.MeshCollisionAPI.Apply(obj.GetPrim()).CreateApproximationAttr('convexHull')
                    else:
                        color=g.find('material/color');rgba=xyz(color,'rgba','0.65 0.67 0.7 1')
                        UsdGeom.Gprim(obj).CreateDisplayColorAttr([Gf.Vec3f(*map(float,rgba[:3]))])
            if name=='nero_camera_color_optical_frame':
                cam=UsdGeom.Camera.Define(stage,path+'/rgb_camera');cam.AddRotateXOp().Set(180.)
                cam.CreateProjectionAttr('perspective');cam.CreateFocalLengthAttr(20.)
                cam.CreateHorizontalApertureAttr(40*np.tan(np.deg2rad(69)/2));cam.CreateVerticalApertureAttr(40*np.tan(np.deg2rad(42)/2))
                cam.CreateClippingRangeAttr(Gf.Vec2f(.05,3.))
                cam.GetPrim().SetCustomDataByKey('sensorBinding','RGB/depth render products must be configured in Isaac Sim; no hardware calibration')
            pending.remove(name)
        if len(pending)==before:raise ValueError('USD frame tree unresolved')
    for j in joints:
        child=j.find('child').get('link');parent=j.find('parent').get('link')
        if child not in physical:continue
        t=transform(j.find('origin'));jp='/nero_d435/joints/'+j.get('name');kind=j.get('type')
        if kind=='fixed':joint=UsdPhysics.FixedJoint.Define(stage,jp);align=np.eye(3)
        else:
            joint=(UsdPhysics.PrismaticJoint if kind=='prismatic' else UsdPhysics.RevoluteJoint).Define(stage,jp)
            axis=xyz(j.find('axis'));align=R.align_vectors(axis.reshape(1,3),np.array([[0.,0.,1.]]))[0].as_matrix()
            joint.CreateAxisAttr('Z');limit=j.find('limit');factor=1 if kind=='prismatic' else 180/np.pi
            joint.CreateLowerLimitAttr(float(limit.get('lower'))*factor);joint.CreateUpperLimitAttr(float(limit.get('upper'))*factor)
            drive=UsdPhysics.DriveAPI.Apply(joint.GetPrim(),'linear' if kind=='prismatic' else 'angular')
            scale=1 if kind=='prismatic' else np.pi/180
            drive.CreateTypeAttr('force');drive.CreateStiffnessAttr((800 if kind=='prismatic' else 200)*scale)
            drive.CreateDampingAttr((20 if kind=='prismatic' else 15)*scale);drive.CreateMaxForceAttr(float(limit.get('effort')))
            drive.CreateTargetPositionAttr(0.)
        if parent!='world':joint.CreateBody0Rel().SetTargets([Sdf.Path(paths[parent])])
        joint.CreateBody1Rel().SetTargets([Sdf.Path(paths[child])]);joint.CreateLocalPos0Attr(Gf.Vec3f(*map(float,t[:3,3])))
        joint.CreateLocalRot0Attr(qf(t[:3,:3]@align));joint.CreateLocalPos1Attr(Gf.Vec3f(0));joint.CreateLocalRot1Attr(qf(align))
    stage.GetRootLayer().Save();stage.GetRootLayer().Export(str(ROOT/'isaac_sim/nero_d435.usd'))

def main():
    for name in ['meshes/compiled','gazebo_classic','isaac_lab']:(ROOT/name).mkdir(parents=True,exist_ok=True)
    u=canonical();assets=mesh_assets(u);build_mjcf(u,assets);build_sdf(u);build_usd(u,assets)
    print('Generated Nero + registered reference bracket URDF, MJCF, SDF and USD for local acceptance.')
if __name__=='__main__':main()
