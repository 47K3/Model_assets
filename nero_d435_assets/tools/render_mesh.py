"""Render a mesh locally using PyBullet TinyRenderer (no hardware/GUI)."""
import argparse
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw
import pybullet as p

parser = argparse.ArgumentParser()
parser.add_argument('mesh', type=Path)
parser.add_argument('output', type=Path)
parser.add_argument('--target', type=float, nargs=3, default=[0, -.0095, 0])
parser.add_argument('--distance', type=float, default=.125)
args = parser.parse_args()
p.connect(p.DIRECT)
visual = p.createVisualShape(p.GEOM_MESH, fileName=str(args.mesh), rgbaColor=[.6,.7,.8,1])
p.createMultiBody(baseMass=0, baseVisualShapeIndex=visual)
canvas = Image.new('RGB',(1500,550),'white')
for col,(yaw,pitch,label) in enumerate([(0,0,'Front'),(45,-25,'Oblique'),(180,0,'Back')]):
    view=p.computeViewMatrixFromYawPitchRoll(args.target,args.distance,yaw,pitch,0,2)
    proj=p.computeProjectionMatrixFOV(42,1,.001,5)
    result=p.getCameraImage(500,500,view,proj,lightDirection=[1,-2,3],shadow=0,renderer=p.ER_TINY_RENDERER)
    im=Image.fromarray(np.asarray(result[2],dtype=np.uint8).reshape(500,500,4)[:,:,:3])
    canvas.paste(im,(500*col,30))
    ImageDraw.Draw(canvas).text((500*col+20,10),label,fill='black')
args.output.parent.mkdir(parents=True,exist_ok=True)
canvas.save(args.output)
p.disconnect()
