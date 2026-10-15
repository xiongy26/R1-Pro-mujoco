#!/usr/bin/env python3
"""Zoomed views of the dustpan for before/after comparison."""
import os, sys
from pathlib import Path

os.environ.setdefault('MUJOCO_GL', 'egl')
PROJECT = Path(__file__).resolve().parent.parent
import mujoco
import numpy as np

xml = (PROJECT / 'web/model/home.xml').read_text()
xml = xml.replace('meshdir="assets"', f'meshdir="{PROJECT}/assets"')
xml = xml.replace('<size memory="192M" />',
                  '<size memory="192M" />\n<visual><global offwidth="1024" offheight="768"/></visual>')
model = mujoco.MjModel.from_xml_string(xml)
data = mujoco.MjData(model)
mujoco.mj_forward(model, data)

renderer = mujoco.Renderer(model, height=768, width=1024)
OUT = PROJECT / 'tmp_shots'
OUT.mkdir(parents=True, exist_ok=True)

# dustpan body pose: storage [0.2, -3.3, 0]
bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'dustpan')
pos = data.xpos[bid]
print('dustpan at', pos)


def look_at(azimuth, elevation, distance, target, name):
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.azimuth = azimuth
    cam.elevation = elevation
    cam.distance = distance
    cam.lookat[:] = target
    renderer.update_scene(data, cam)
    px = renderer.render()
    from PIL import Image
    Image.fromarray(px).save(OUT / f'{name}.png')
    print('saved', name)


center = [0.2, -3.15, 0.35]
look_at(180, -20, 1.6, center, sys.argv[1] + '_side')
look_at(180, -55, 1.6, center, sys.argv[1] + '_high')
look_at(160, -10, 1.2, [0.2, -3.2, 0.25], sys.argv[1] + '_low')
