"""View the model at Nero's official home pose without physics stepping."""
import argparse,time
import mujoco
import mujoco.viewer
from preview_common import VIEWS,load_preview,camera_preset
parser=argparse.ArgumentParser()
parser.add_argument('--view',choices=VIEWS,default='overview')
args=parser.parse_args()
model,data=load_preview()
with mujoco.viewer.launch_passive(model,data) as viewer:
    camera=camera_preset(model,data,args.view)
    viewer.cam.lookat[:]=camera.lookat
    viewer.cam.distance=camera.distance
    viewer.cam.azimuth=camera.azimuth
    viewer.cam.elevation=camera.elevation
    viewer.opt.geomgroup[3]=0
    while viewer.is_running():
        with viewer.lock():
            mujoco.mj_forward(model,data)
        viewer.sync();time.sleep(.03)
