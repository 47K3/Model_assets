"""Write a local review manifest and SHA256 inventory; never upload or push."""
from pathlib import Path
import hashlib,json
ROOT=Path(__file__).resolve().parents[1]
def main():
    files=[p for p in ROOT.rglob('*') if p.is_file() and '__pycache__' not in p.parts and p.name not in ['SHA256SUMS','asset_manifest.json']]
    manifest={'name':'nero_d435_assets','version':'0.1.4-local-review','publication_status':'HARDWARE_ACCEPTANCE_PENDING',
              'assembly_status':'NOMINAL_REFERENCE_BRACKET_FIT_PENDING_USER_ACCEPTANCE','conversion_status':'MULTI_SIM_FILES_GENERATED_ROUND_CONNECTOR_ARCHIVED',
              'hardware_connected':False,'kinematic_base':'new official Nero 7 arm joints plus 2 physical fingers',
              'calibration_acceptance':json.loads((ROOT/'config/camera_calibration.json').read_text())['calibration_acceptance'],
              'default_pose':json.loads((ROOT/'joint_metadata.json').read_text())['default_pose'],
              'units':{'simulation':'meter','URDF_MJCF_SDF_angles':'radian','USD_angular_limits':'degree','source_cad_and_step':'millimeter'},
              'not_passed':['hardware mounting and screw fit','absolute accuracy and grasp placement after joint re-zeroing','Isaac Sim PhysX runtime','Isaac Lab runtime','Gazebo Sim runtime'],
              'entries':{'urdf':'urdf/nero_d435.urdf','ros2':'urdf/nero_d435.ros.urdf','mujoco':'mujoco/scene.xml','gazebo_sim':'gazebo/model.sdf','gazebo_classic':'gazebo_classic/nero_d435.preview.sdf','isaac_sim':'isaac_sim/nero_d435.usd','isaac_lab':'isaac_lab/model_cfg.py',
                         'camera_calibration':'config/camera_calibration.json'},
              'files':[{'path':str(p.relative_to(ROOT)),'bytes':p.stat().st_size,'sha256':hashlib.sha256(p.read_bytes()).hexdigest()} for p in sorted(files)]}
    path=ROOT/'asset_manifest.json';path.write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
    files.append(path)
    (ROOT/'SHA256SUMS').write_text(''.join(f'{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.relative_to(ROOT)}\n' for p in sorted(files)))
    print(json.dumps({'files_hashed':len(files),'asset_bytes':sum(p.stat().st_size for p in files),'upload_performed':False}))
if __name__=='__main__':main()
