#!/usr/bin/env python3
"""渲染修复前后家务抓取前各阶段姿态对比（travel / above / grasp）。"""
import json
from pathlib import Path

import os
os.environ.setdefault('MUJOCO_GL', 'egl')
import mujoco

ROOT = Path(__file__).resolve().parents[2]
xml_text = (ROOT / 'web/model/home.xml').read_text()
xml_text = xml_text.replace('meshdir="assets"', f'meshdir="{ROOT / "assets"}"')
import re
xml_text = re.sub(r'(<option[^>]*>)', r'\1<visual><global offwidth="1280" offheight="1024"/></visual>', xml_text, count=1) if '<visual>' not in xml_text else re.sub(r'offwidth="\d+"', 'offwidth="1280"', re.sub(r'offheight="\d+"', 'offheight="1024"', xml_text))
model = mujoco.MjModel.from_xml_string(xml_text)
data = mujoco.MjData(model)
cfg = json.loads((ROOT / 'web/model/poses.json').read_text())
old = json.loads((ROOT / 'work/poses_before_upright.json').read_text())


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


def render(path, cam_pos, look, size=(768, 640)):
    renderer = mujoco.Renderer(model, height=size[1], width=size[0])
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = look
    import math
    fwd = [l - p for l, p in zip(look, cam_pos)]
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


def travel_pose(source):
    t = dict(source['home'])
    for side in ['left', 'right']:
        t[f'{side}_arm_joint1'] = .95
        t[f'{side}_arm_joint2'] = .12 if side == 'left' else -.12
        t[f'{side}_arm_joint3'] = 0
        t[f'{side}_arm_joint4'] = -1.25
        t[f'{side}_arm_joint5'] = 0
        t[f'{side}_arm_joint6'] = -.15
        t[f'{side}_arm_joint7'] = 0
    for i in range(1, 5):
        t[f'torso_joint{i}'] = 0
    return t


def old_travel(source):
    t = dict(source['home'])
    for side in ['left', 'right']:
        for i, q in [[1, 0], [2, 0], [3, 0], [4, -1], [5, 0], [6, 0], [7, 0]]:
            t[f'{side}_arm_joint{i}'] = q
    return t


hand = sid('grasp_site')
out = Path(__file__).parent / 'shots_v2'
out.mkdir(exist_ok=True)
items = {i['name']: i for i in cfg['items'] if i.get('room')}
scenes = {
    'kitchen': (items['chore_kitchen'], cfg['plans']['chore_kitchen'], old['plans']['chore_kitchen']),
    'bed_a': (items['chore_bed_a'], cfg['plans']['chore_bed_a'], old['plans']['chore_bed_a']),
}
# 行进姿态（新旧）在待命位
for tag, pose in (('new', travel_pose(cfg)), ('old', old_travel(cfg))):
    set_pose(pose, cfg['startBase'])
    p = data.site_xpos[hand]
    print(f'travel_{tag}: hand=({p[0]:.3f},{p[1]:.3f},{p[2]:.3f})')
    render(str(out / f'travel_{tag}_side.png'), [cfg['startBase'][0] + 2.2, cfg['startBase'][1] - 2.0, 1.5], [cfg['startBase'][0], cfg['startBase'][1], 0.9])

for name, (item, plan, plan_old) in scenes.items():
    base = item['base']
    for tag, pose_new, pose_old in (('above', plan['above'], plan_old['above']), ('grasp', plan['grasp'], plan_old['grasp'])):
        for ver, pose in (('new', pose_new), ('old', pose_old)):
            set_pose(pose, base)
            p = data.site_xpos[hand]
            print(f'{name}_{tag}_{ver}: hand=({p[0]:.3f},{p[1]:.3f},{p[2]:.3f})')
            render(str(out / f'{name}_{tag}_{ver}_side.png'), [base[0] + 2.2, base[1] - 2.0, 1.5], [base[0], base[1], 0.9])
            render(str(out / f'{name}_{tag}_{ver}_front.png'), [base[0] + .4, base[1] - 2.6, 1.4], [base[0], base[1], 0.85])
print('done')
