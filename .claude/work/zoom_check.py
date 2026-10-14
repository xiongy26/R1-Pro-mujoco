#!/usr/bin/env python3
"""One-off close-ups: chore station mug + printer rack print object."""
import os, sys
os.environ.setdefault('MUJOCO_GL', 'egl')
from pathlib import Path
PROJECT = Path(__file__).resolve().parent.parent.parent
import mujoco
import numpy as np

xml = (PROJECT / 'web/model/home.xml').read_text()
xml = xml.replace('meshdir="assets"', f'meshdir="{PROJECT}/assets"')
xml = xml.replace('<size memory="192M" />',
                  '<size memory="192M" />\n<visual><global offwidth="1280" offheight="960"/></visual>')
model = mujoco.MjModel.from_xml_string(xml)
data = mujoco.MjData(model)
mujoco.mj_forward(model, data)
renderer = mujoco.Renderer(model, height=960, width=1280)
OUT = PROJECT / 'tmp_shots'

def look_at(azimuth, elevation, distance, target, name):
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.azimuth, cam.elevation, cam.distance = azimuth, elevation, distance
    cam.lookat[:] = target
    renderer.update_scene(data, cam)
    renderer._scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False
    from PIL import Image
    Image.fromarray(renderer.render()).save(OUT / name)
    print('saved', name)

# chore station in bed_a: tables at [0.65, 6.0] and [0.65, 6.9], cup on source top z=.75
look_at(180, -25, 1.6, [0.65, 6.2, 0.80], 'zoom_chore_mug.png')
# printer rack: print object at world ~[1.91, -1.95, ~1.0]
look_at(150, -15, 1.4, [1.95, -1.95, 1.0], 'zoom_print_object.png')
# bedside lamp close-up bed_a: [x+1.27, 9.6] with x=( -3+2.5)/2=-0.25 -> [1.02, 9.6]
look_at(200, -10, 1.2, [1.02, 9.6, 0.85], 'zoom_bedside_lamp.png')
# plant pot corner
look_at(140, -20, 1.5, [-2.70, -2.55, 0.4], 'zoom_plant_pot.png')
# kitchen kettle
look_at(-70, -15, 1.2, [7.45, -3.68, 1.05], 'zoom_kettle.png')
