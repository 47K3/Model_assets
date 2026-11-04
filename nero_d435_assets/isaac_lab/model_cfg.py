"""Isaac Lab 2.3.x reference configuration; runtime has not been tested locally.

The USD assembly is for inspection pending mechanical fit acceptance.
Two finger joints need paired targets q2=-q1; no PhysX mimic schema is authored.
"""
from pathlib import Path
import isaaclab.sim as sim_utils
from isaaclab.assets import ArticulationCfg
from isaaclab.actuators import ImplicitActuatorCfg

NERO_D435_CFG=ArticulationCfg(
    prim_path='/World/Nero',
    spawn=sim_utils.UsdFileCfg(
        usd_path=str(Path(__file__).resolve().parents[1]/'isaac_sim/nero_d435.usd'),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(enabled_self_collisions=False),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.,0.,0.),joint_pos={'joint[1-7]':0.,'gripper_joint1':0.,'gripper_joint2':0.},joint_vel={'.*':0.},
    ),
    actuators={
        'arm':ImplicitActuatorCfg(joint_names_expr=['joint[1-7]'],effort_limit_sim=100.,velocity_limit_sim=5.,stiffness=200.,damping=15.),
        'gripper':ImplicitActuatorCfg(joint_names_expr=['gripper_joint[12]'],effort_limit_sim=10.,velocity_limit_sim=3.,stiffness=800.,damping=20.),
    },
)

def symmetric_finger_targets(opening_m):
    """Return targets in explicit [gripper_joint1, gripper_joint2] order."""
    width=max(0.,min(.1,float(opening_m)))
    return [width/2,-width/2]
