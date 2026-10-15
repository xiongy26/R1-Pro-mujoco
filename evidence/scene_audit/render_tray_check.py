"""One-off: render tray-verification shots (clean dining table + tray on cabinet)."""
import os
from pathlib import Path

os.environ.setdefault('MUJOCO_GL', 'egl')
PROJECT = Path(__file__).resolve().parent.parent.parent
import mujoco
from PIL import Image

xml = (PROJECT / 'web/model/home.xml').read_text()
xml = xml.replace('meshdir="assets"', f'meshdir="{PROJECT}/assets"')
xml = xml.replace('<size memory="192M" />',
                  '<size memory="192M" />\n<visual><global offwidth="1024" offheight="768"/></visual>')
model = mujoco.MjModel.from_xml_string(xml)
data = mujoco.MjData(model)
mujoco.mj_forward(model, data)
renderer = mujoco.Renderer(model, height=768, width=1024)

OUT = Path(__file__).resolve().parent

for name, (az, el, d, t) in {
    'table_clean': (170, -55, 2.4, [2.0, -0.55, 0.72]),
    'cabinet_tray': (-40, -40, 1.8, [2.54, 2.42, 0.85]),
    'context': (-25, -28, 3.6, [2.35, 0.75, 0.6]),
}.items():
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.azimuth, cam.elevation, cam.distance = az, el, d
    cam.lookat[:] = t
    renderer.update_scene(data, cam)
    renderer._scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False
    Image.fromarray(renderer.render()).save(OUT / f'{name}.png')
    print('saved', name)
