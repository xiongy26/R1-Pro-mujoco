#!/usr/bin/env python3
"""FK/IK 探针：验证自然行进姿态与直立躯干抓取方案的可行性，渲染对比图。"""
import json
import math
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
xml_text = (ROOT / 'web/model/home.xml').read_text()
xml_text = xml_text.replace('meshdir="assets"', f'meshdir="{ROOT / "assets"}"')
xml_text = xml_text.replace('<option', '<visual><global offwidth="1280" offheight="1024"/></visual><option', 1)
model = mujoco.MjModel.from_xml_string(xml_text)
data = mujoco.MjData(model)
cfg = json.loads((ROOT / 'web/model/poses.json').read_text())

NAMES = [f'torso_joint{i}' for i in range(1, 5)] + [f'right_arm_joint{i}' for i in range(1, 8)]
ADRS = [int(model.joint(n).qposadr[0]) for n in NAMES]
BOUNDS = np.array([model.joint(n).range for n in NAMES])
SITE = model.site('grasp_site').id
BASE_JOINTS = ('base_slide_x', 'base_slide_y', 'base_hinge_z')

# 候选自然行进姿态：躯干直立，上臂垂到体侧（joint1 正值=向后下），肘弯前臂抱腹。
FOLDED = {'torso_joint1': 0.0, 'torso_joint2': 0.0, 'torso_joint3': 0.0, 'torso_joint4': 0.0,
          'right_arm_joint1': .95, 'right_arm_joint2': -.12, 'right_arm_joint3': 0.0,
          'right_arm_joint4': -1.25, 'right_arm_joint5': 0.0, 'right_arm_joint6': -.15,
          'right_arm_joint7': 0.0,
          'left_arm_joint1': .95, 'left_arm_joint2': .12, 'left_arm_joint3': 0.0,
          'left_arm_joint4': -1.25, 'left_arm_joint5': 0.0, 'left_arm_joint6': -.15,
          'left_arm_joint7': 0.0}


def set_all(pose, base):
    mujoco.mj_resetData(model, data)
    for n, q in pose.items():
        data.qpos[model.joint(n).qposadr] = q
    for n, q in zip(BASE_JOINTS, base):
        data.qpos[model.joint(n).qposadr] = q
    mujoco.mj_forward(model, data)


def solve_upright(point, base, x0, rot=None, torso_pull=.05):
    for n, q in zip(BASE_JOINTS, base):
        data.qpos[model.joint(n).qposadr] = q
    desired = np.eye(3) if rot is None else rot

    def error(q):
        data.qpos[ADRS] = q
        mujoco.mj_forward(model, data)
        r = Rotation.from_matrix(desired.T @ data.site_xmat[SITE].reshape(3, 3)).as_rotvec()
        return np.r_[9 * (data.site_xpos[SITE] - point), r, torso_pull * q[:4], .006 * q[4:]]

    result = least_squares(error, x0, bounds=(BOUNDS[:, 0] + 1e-4, BOUNDS[:, 1] - 1e-4), max_nfev=1200)
    data.qpos[ADRS] = result.x
    mujoco.mj_forward(model, data)
    dist = np.linalg.norm(data.site_xpos[SITE] - point)
    angle = np.linalg.norm(Rotation.from_matrix(desired.T @ data.site_xmat[SITE].reshape(3, 3)).as_rotvec())
    return {n: float(v) for n, v in zip(NAMES, result.x)}, dist, angle


def render(path, cam_pos, look, size=(620, 540)):
    renderer = mujoco.Renderer(model, height=size[1], width=size[0])
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    fwd = [l - p for l, p in zip(look, cam_pos)]
    cam.lookat[:] = look
    cam.azimuth = math.degrees(math.atan2(fwd[1], fwd[0]))
    cam.elevation = math.degrees(math.asin(fwd[2] / math.hypot(*fwd)))
    cam.distance = math.hypot(*fwd)
    renderer.update_scene(data, cam)
    Image.fromarray(renderer.render()).save(path)
    renderer.close()


out = Path(__file__).parent / 'shots'
# 1) 候选行进姿态（折叠臂+直立躯干）
set_all(FOLDED, cfg['startBase'])
p = data.site_xpos[SITE]
print(f'folded travel: right hand=({p[0]:.2f},{p[1]:.2f},{p[2]:.2f})')
render(str(out / 'cand_travel_side.png'), [cfg['startBase'][0] + 2.0, cfg['startBase'][1] - 1.8, 1.4],
       [cfg['startBase'][0], cfg['startBase'][1], 0.9])
render(str(out / 'cand_travel_front.png'), [cfg['startBase'][0] + 0.2, cfg['startBase'][1] - 2.4, 1.3],
       [cfg['startBase'][0], cfg['startBase'][1], 0.9])

# 2) 直立躯干 IK：厨房杯 对准/抓取
item = next(i for i in cfg['items'] if i.get('room') == 'kitchen')
pick = np.array(item['pos']) + [0, 0, item['graspHeight']]
x0 = np.array([FOLDED[n] for n in NAMES])
grasp, dg, ag = solve_upright(pick, item['base'], x0)
print(f'kitchen grasp upright: dist={dg:.4f} angle={ag:.4f} torso={ [round(grasp[n],3) for n in NAMES[:4]] }')
above, da, aa = solve_upright(pick + [0, 0, .25], item['base'], np.array([grasp[n] for n in NAMES]))
print(f'kitchen above  upright: dist={da:.4f} angle={aa:.4f} torso={ [round(above[n],3) for n in NAMES[:4]] }')
set_all({**FOLDED, **above}, item['base'])
render(str(out / 'cand_kitchen_above.png'), [item['base'][0] + 2.0, item['base'][1] - 2.0, 1.5],
       [item['base'][0] + .3, item['base'][1], 0.9])
set_all({**FOLDED, **grasp}, item['base'])
render(str(out / 'cand_kitchen_grasp.png'), [item['base'][0] + 2.0, item['base'][1] - 2.0, 1.5],
       [item['base'][0] + .3, item['base'][1], 0.9])

# 3) 簸箕手柄直立抓取（清洁工具区）
pan = cfg['dustpan']
point = np.array(pan['storage']) + [0, .503, .87]
base = [pan['storage'][0] - .67, pan['storage'][1] + .453, 0]
rot = Rotation.from_euler('y', -np.pi / 2).as_matrix()
g2, d2, a2 = solve_upright(point, base, x0, rot)
print(f'dustpan grasp upright: dist={d2:.4f} angle={a2:.4f} torso={ [round(g2[n],3) for n in NAMES[:4]] }')
set_all({**FOLDED, **g2}, base)
render(str(out / 'cand_dustpan_grasp.png'), [base[0] + 2.0, base[1] - 2.0, 1.5], [base[0] + .3, base[1], 0.8])
print('done')
