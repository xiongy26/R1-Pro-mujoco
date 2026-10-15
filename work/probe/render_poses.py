#!/usr/bin/env python3
"""渲染家务任务抓取前各阶段的机器人姿态，定位“抓取前动作奇怪”的问题。"""
import json
import sys
from pathlib import Path

import mujoco

ROOT = Path(__file__).resolve().parents[2]
xml_text = (ROOT / 'web/model/home.xml').read_text()
xml_text = xml_text.replace('meshdir="assets"', f'meshdir="{ROOT / "assets"}"')
import re
xml_text = re.sub(r'(<option[^>]*>)', r'\1<visual><global offwidth="1280" offheight="1024"/></visual>', xml_text, count=1) if '<visual>' not in xml_text else re.sub(r'offwidth="\d+"', 'offwidth="1280"', re.sub(r'offheight="\d+"', 'offheight="1024"', xml_text))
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


def render(path, cam_pos, look=None, size=(768, 640)):
    renderer = mujoco.Renderer(model, height=size[1], width=size[0])
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = cam_pos
    look = look if look else [cam_pos[0], cam_pos[1] - 1, cam_pos[2] - .2]
    fwd = [l - p for l, p in zip(look, cam_pos)]
    import math
    yaw = math.atan2(fwd[1], fwd[0])
    pitch = math.asin(fwd[2] / math.hypot(*fwd))
    cam.azimuth = math.degrees(yaw)
    cam.elevation = math.degrees(pitch)
    cam.distance = math.hypot(*fwd)
    renderer.update_scene(data, cam)
    pixels = renderer.render()
    from PIL import Image
    Image.fromarray(pixels).save(path)
    renderer.close()


hand = sid('grasp_site')
home_pose = cfg['home']
travel = dict(home_pose)
for side in ['left', 'right']:
    for i, q in [[1, 0], [2, 0], [3, 0], [4, -1], [5, 0], [6, 0], [7, 0]]:
        travel[f'{side}_arm_joint{i}'] = q

stages = {
    'home': (home_pose, cfg['startBase']),
    'travel': (travel, cfg['startBase']),
    'kitchen_above': (cfg['plans']['chore_kitchen']['above'], [6.1, -0.85, 0]),
    'kitchen_grasp': (cfg['plans']['chore_kitchen']['grasp'], [6.1, -0.85, 0]),
    'bed_a_above': (cfg['plans']['chore_bed_a']['above'], [-0.15, 5.95, 0]),
    'bed_a_grasp': (cfg['plans']['chore_bed_a']['grasp'], [-0.15, 5.95, 0]),
}
for name, (pose, base) in stages.items():
    set_pose(pose, base)
    p = data.site_xpos[hand]
    print(f'{name}: hand=({p[0]:.3f},{p[1]:.3f},{p[2]:.3f})')
    out = Path(__file__).parent / 'shots'
    out.mkdir(exist_ok=True)
    # 侧后方视角，接近用户截图的机位
    render(str(out / f'{name}_side.png'), [base[0] + 2.2, base[1] - 2.0, 1.5],
           look=[base[0], base[1], 0.9])
    render(str(out / f'{name}_front.png'), [base[0] + 0.4, base[1] - 2.6, 1.4],
           look=[base[0], base[1], 0.9])
print('done')
