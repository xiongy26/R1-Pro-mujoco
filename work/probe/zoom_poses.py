#!/usr/bin/env python3
"""近距离渲染抓取前各阶段姿态（旅行姿态/抬臂/对准/接近），机位仿照用户截图。"""
import json
import math
from pathlib import Path

import mujoco

ROOT = Path(__file__).resolve().parents[2]
xml_text = (ROOT / 'web/model/home.xml').read_text()
xml_text = xml_text.replace('meshdir="assets"', f'meshdir="{ROOT / "assets"}"')
xml_text = xml_text.replace('<option', '<visual><global offwidth="1280" offheight="1024"/></visual><option', 1)
model = mujoco.MjModel.from_xml_string(xml_text)
data = mujoco.MjData(model)
cfg = json.loads((ROOT / 'web/model/poses.json').read_text())


def jid(name):
    return mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT.value, name)


def sid(name):
    return mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE.value, name)


def set_pose(pose, base):
    mujoco.mj_resetData(model, data)
    for name, value in pose.items():
        data.qpos[model.jnt_qposadr[jid(name)]] = value
    for i, name in enumerate(['base_slide_x', 'base_slide_y', 'base_hinge_z']):
        data.qpos[model.jnt_qposadr[jid(name)]] = base[i]
    mujoco.mj_forward(model, data)


def render(path, cam_pos, look, size=(640, 560)):
    renderer = mujoco.Renderer(model, height=size[1], width=size[0])
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    fwd = [l - p for l, p in zip(look, cam_pos)]
    cam.lookat[:] = look
    cam.azimuth = math.degrees(math.atan2(fwd[1], fwd[0]))
    cam.elevation = math.degrees(math.asin(fwd[2] / math.hypot(*fwd)))
    cam.distance = math.hypot(*fwd)
    renderer.update_scene(data, cam)
    from PIL import Image
    Image.fromarray(renderer.render()).save(path)
    renderer.close()


hand = sid('grasp_site')
home_pose = cfg['home']
travel = dict(home_pose)
for side in ['left', 'right']:
    for i, q in [[1, 0], [2, 0], [3, 0], [4, -1], [5, 0], [6, 0], [7, 0]]:
        travel[f'{side}_arm_joint{i}'] = q

out = Path(__file__).parent / 'shots'
views = {
    'close_right': (2.6, -2.4, 1.6),
    'close_front': (1.2, -2.8, 1.2),
}
for name, (pose, base) in {
    'travel': (travel, cfg['startBase']),
    'home': (home_pose, cfg['startBase']),
    'kitchen_above': (cfg['plans']['chore_kitchen']['above'], [6.1, -0.85, 0]),
    'kitchen_grasp': (cfg['plans']['chore_kitchen']['grasp'], [6.1, -0.85, 0]),
    'bed_a_above': (cfg['plans']['chore_bed_a']['above'], [-0.15, 5.95, 0]),
    'bed_a_grasp': (cfg['plans']['chore_bed_a']['grasp'], [-0.15, 5.95, 0]),
}.items():
    set_pose(pose, base)
    p = data.site_xpos[hand]
    torso_z = data.xpos[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY.value, 'torso_link3')][2]
    print(f'{name}: hand=({p[0]:.2f},{p[1]:.2f},{p[2]:.2f}) torso3_z={torso_z:.2f}')
    for tag, off in views.items():
        render(str(out / f'zoom_{name}_{tag}.png'), [base[0] + off[0], base[1] + off[1], off[2]],
               [base[0] + .1, base[1], 0.9])
print('done')
