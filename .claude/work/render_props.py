#!/usr/bin/env python3
"""Scratch: render close-up views of the rebuilt props for visual review."""
import os
from pathlib import Path

os.environ.setdefault('MUJOCO_GL', 'egl')
PROJECT = Path('/home/xy/multica_workspaces_desktop-multica.xiongy.space/merope-sal5-517836feb70a/mero-36-82402db349a4/worktree')
import mujoco
from PIL import Image

xml = (PROJECT / 'web/model/home.xml').read_text()
xml = xml.replace('meshdir="assets"', f'meshdir="{PROJECT}/assets"')
xml = xml.replace('<size memory="192M" />',
                  '<size memory="192M" />\n<visual><global offwidth="1280" offheight="960"/></visual>')
model = mujoco.MjModel.from_xml_string(xml)
data = mujoco.MjData(model)
mujoco.mj_forward(model, data)
print('nmesh =', model.nmesh, 'ngeom =', model.ngeom)

renderer = mujoco.Renderer(model, height=960, width=1280)
OUT = PROJECT / '.claude/work/shots'
OUT.mkdir(parents=True, exist_ok=True)

views = {
    'table_close':  (-155, -32, 1.7, [1.85, -.55, .82]),
    'table_side':   (-115, -18, 1.3, [1.85, -.55, .80]),
    'sofa_items':   (-140, -35, 1.9, [-1.55, 1.72, .52]),
    'chore_kitchen': (-95, -28, 1.4, [6.9, -.8, .78]),
    'vase_plant':   (-120, -25, 2.6, [.6, -1.2, .5]),
    'kettle':       (-90, -30, 1.2, [7.45, -3.6, 1.0]),
}
for name, (az, el, dist, target) in views.items():
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.azimuth, cam.elevation, cam.distance = az, el, dist
    cam.lookat[:] = target
    renderer.update_scene(data, cam)
    renderer._scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False
    Image.fromarray(renderer.render()).save(OUT / f'{name}.png')
    print('saved', name)
