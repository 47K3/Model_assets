"""Render the real MJCF locally using EGL; no simulation stepping or hardware."""
import os
os.environ.setdefault('MUJOCO_GL', 'egl')
import argparse
import json
from PIL import Image
import mujoco
from OpenGL import GL
from preview_common import ROOT, VIEWS, load_preview, camera_preset, visual_options


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--width', type=int, default=1400)
    parser.add_argument('--height', type=int, default=1000)
    args = parser.parse_args()
    model, data = load_preview()
    model.vis.global_.offwidth = args.width
    model.vis.global_.offheight = args.height
    output = ROOT / 'previews'
    output.mkdir(exist_ok=True)
    files = {}
    with mujoco.Renderer(model, width=args.width, height=args.height) as renderer:
        renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = True
        for name in VIEWS:
            camera = camera_preset(model, data, name)
            renderer.update_scene(data, camera=camera, scene_option=visual_options())
            pixels = renderer.render()
            filename = ROOT / 'preview.png' if name == 'overview' else output / f'{name}.png'
            Image.fromarray(pixels).save(filename)
            files[name] = str(filename.relative_to(ROOT))
        version = GL.glGetString(GL.GL_VERSION).decode()
        device = GL.glGetString(GL.GL_RENDERER).decode()
    report = {'renderer': 'actual MuJoCo MJCF offscreen render', 'mujoco_version': mujoco.__version__,
              'opengl': version, 'device': device, 'size_px': [args.width, args.height],
              'scene': 'mujoco/preview_scene.xml', 'pose': 'joint_metadata.json:initial_pose (nero_home)',
              'physics_stepped': False, 'files': files}
    (output / 'render_info.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
