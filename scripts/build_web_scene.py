#!/usr/bin/env python3
"""构建生活化居家清洁场景及受关节限位约束的抓取/清扫轨迹。"""
from pathlib import Path
import json
import sys
import xml.etree.ElementTree as ET
import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parent))
from export_robot_xml import PROJECT_ROOT, HOME_QPOS_BY_JOINT

OUT = PROJECT_ROOT / 'web/model'
OUT.mkdir(parents=True, exist_ok=True)
root = ET.Element('mujoco', model='r1_pro_lived_in_home')
ET.SubElement(root, 'compiler', angle='radian', meshdir='assets', fusestatic='false')
ET.SubElement(root, 'option', timestep='0.002', integrator='implicitfast', gravity='0 0 -9.81', iterations='35', jacobian='sparse')
ET.SubElement(root, 'size', memory='192M')
robot = ET.parse(PROJECT_ROOT / 'assets/r1_pro/r1_pro_robot.xml').getroot()
for g in robot.iter('geom'):
    if g.get('mesh', '').endswith('_collision'):
        g.set('group', '3')
    elif g.get('mesh'):
        g.set('rgba', '0.77 0.79 0.80 1')
for side in ('left', 'right'):
    for i, sign in ((1, 1), (2, -1)):
        body = next(b for b in robot.iter('body') if b.get('name') == f'{side}_gripper_finger_link{i}')
        for old in list(body.findall('geom')):
            if old.get('type') == 'box':
                body.remove(old)
        ET.SubElement(body, 'geom', name=f'{side}_pad{i}', type='box', size='0.018 0.003 0.038',
                      pos=f'0 {-sign * .01} 0', rgba='.14 .18 .18 1', friction='3 .08 .04',
                      condim='6', mass='.005', solref='.004 1', solimp='.98 .99 .001')
for actuator in robot.iter('general'):
    if 'gripper_finger' in actuator.get('joint', ''):
        actuator.set('gainprm', '3000')
        actuator.set('biasprm', '0 -3000 -15')
for child in robot:
    root.append(child)
world = root.find('worldbody')


def fmt(v):
    return ' '.join(f'{x:.7g}' for x in v)


def geom(parent, name, typ, pos, size, color, **kwargs):
    return ET.SubElement(parent, 'geom', name=name, type=typ, pos=fmt(pos), size=fmt(size), rgba=color, **kwargs)


def fixed(name, typ, pos, size, color, **kwargs):
    if name == 'floor' or name.startswith('dustpan_'):
        kwargs.setdefault('solref', '.004 1')
        kwargs.setdefault('solimp', '.995 .999 .001')
    return geom(world, name, typ, pos, size, color, **kwargs)


# 6.8 × 5.8 m 客厅：真实比例家具及通行空间。
fixed('floor', 'plane', [0, 0, 0], [7, 7, .1], '.70 .58 .43 1', friction='.4 .005 .0001')
fixed('wall_back', 'box', [.4, 2.85, 1.38], [3.5, .06, 1.38], '.90 .88 .82 1')
fixed('wall_left', 'box', [-3.05, .0, 1.38], [.06, 2.85, 1.38], '.89 .88 .84 1')
for name, pos, size in [('skirting_back', [.4, 2.77, .075], [3.5, .015, .075]),
                        ('skirting_left', [-2.97, .0, .075], [.015, 2.85, .075])]:
    fixed(name, 'box', pos, size, '.95 .93 .88 1')
# 沙发面向房间，坐垫顶高 0.50 m。
fixed('sofa_plinth', 'box', [-1.65, 1.96, .16], [1.08, .44, .14], '.23 .27 .25 1')
fixed('sofa_base', 'box', [-1.65, 1.96, .30], [1.10, .46, .14], '.50 .59 .55 1')
fixed('sofa_back', 'box', [-1.65, 2.34, .67], [1.13, .12, .40], '.46 .55 .51 1')
for i, x in enumerate((-2.83, -.47)):
    fixed(f'sofa_arm_{i}', 'box', [x, 1.97, .54], [.11, .47, .27], '.46 .55 .51 1')
for i, x in enumerate((-2.30, -1.64, -.98)):
    fixed(f'sofa_cushion_{i}', 'box', [x, 1.90, .455], [.315, .36, .045], '.57 .65 .60 1')
# 餐桌有真实桌腿，避免把桌下全部封成实体。
fixed('table_top', 'box', [2.0, -.1, .725], [.65, .50, .025], '.59 .39 .22 1')
for x in (1.44, 2.56):
    for y in (-.49, .29):
        fixed(f'table_leg_{x}_{y}', 'box', [x, y, .35], [.035, .035, .35], '.29 .22 .16 1')
# 沙发旁边的边几和收纳篮；篮底是放置判据对应的物理表面。
fixed('side_table_top', 'box', [.0, 1.96, .505], [.38, .38, .025], '.48 .32 .20 1')
for x in (-.27, .27):
    for y in (1.69, 2.23):
        fixed(f'side_table_leg_{x}_{y}', 'box', [x, y, .24], [.025, .025, .24], '.23 .20 .15 1')
fixed('basket_bottom', 'box', [0, 1.96, .55], [.28, .27, .02], '.57 .43 .27 1')
for name, pos, size in [('basket_left', [-.28, 1.96, .67], [.018, .27, .10]),
                        ('basket_right', [.28, 1.96, .67], [.018, .27, .10]),
                        ('basket_back', [0, 2.23, .67], [.28, .018, .10]),
                        ('basket_front', [0, 1.69, .67], [.28, .018, .10])]:
    fixed(name, 'box', pos, size, '.64 .50 .32 1')
# 桌面收纳托盘。
fixed('tray_bottom', 'box', [1.98, -.03, .760], [.20, .30, .01], '.35 .46 .44 1')
for name, pos, size in [('tray_back', [2.18, -.03, .783], [.009, .30, .023]),
                        ('tray_left', [1.98, -.33, .783], [.20, .009, .023]),
                        ('tray_right', [1.98, .27, .783], [.20, .009, .023])]:
    fixed(name, 'box', pos, size, '.38 .49 .46 1')
# 茶几在沙发侧面，保持抓取前方通道畅通。
fixed('coffee_top', 'box', [-2.0, -.35, .39], [.65, .34, .025], '.54 .34 .18 1')
for x in (-2.48, -1.52):
    fixed(f'coffee_leg_{x}', 'box', [x, -.35, .18], [.035, .25, .18], '.26 .21 .17 1')
fixed('rug', 'box', [-1.80, -.35, .006], [1.15, .74, .006], '.73 .72 .63 1', contype='0', conaffinity='0')
fixed('cabinet_body', 'box', [2.54, 2.45, .44], [.72, .30, .40], '.53 .35 .20 1')
fixed('cabinet_top', 'box', [2.54, 2.45, .86], [.75, .33, .025], '.57 .39 .22 1')
# 簸箕带斜坡入口；碎屑由扫帚碰撞推入，不做消失动画。
fixed('dustpan_ramp', 'box', [.98, .75, .010], [.25, .12, .002], '.19 .29 .30 1', euler='.10 0 0', friction='.65 .005 .0001')
fixed('dustpan_base', 'box', [.98, .98, .014], [.25, .12, .010], '.19 .29 .30 1')
for x in (.72, 1.24):
    fixed(f'dustpan_side_{x}', 'box', [x, .86, .050], [.012, .25, .05], '.22 .33 .34 1')
fixed('dustpan_back', 'box', [.98, 1.11, .05], [.26, .012, .05], '.22 .33 .34 1')

# 大型封闭式 FDM 打印机，前方留出机器人取件通道。
printer_pos = [1.98, -1.95, .89]
fixed('printer_plinth', 'box', [1.98, -1.95, .35], [.55, .47, .35], '.13 .18 .21 1')
fixed('printer_bed', 'box', [1.98, -1.95, .70], [.48, .40, .05], '.22 .28 .30 1')
for px in (2.49,):
    for py in (-2.38, -1.52):
        fixed(f'printer_column_{px}_{py}', 'box', [px, py, 1.35], [.035, .035, .55], '.16 .23 .27 1')
fixed('printer_header', 'box', [1.98, -1.95, 1.91], [.55, .47, .045], '.19 .27 .30 1')
fixed('printer_rail', 'box', [1.98, -1.95, 1.30], [.48, .025, .025], '.65 .70 .72 1', contype='0', conaffinity='0')
fixed('printer_screen', 'box', [1.43, -1.96, .99], [.025, .15, .10], '.12 .55 .61 1', contype='0', conaffinity='0')
fixed('printer_spool', 'cylinder', [2.53, -1.96, 1.64], [.14, .05], '.22 .64 .62 1', euler='0 1.5707963 0', contype='0', conaffinity='0')
fixed('shelf_table_top', 'box', [1.98, 1.65, .725], [.40, .40, .025], '.59 .39 .22 1')
for px in (1.65, 2.31):
    for py in (1.32, 1.98):
        fixed(f'shelf_table_leg_{px}_{py}', 'box', [px, py, .35], [.025, .025, .35], '.29 .22 .16 1')
rack = {'name': 'printed_shelf', 'label': '双层置物架', 'area': 'printer',
        'pos': printer_pos, 'target': [1.98, 1.65, .89], 'size': [.024, .045],
        'graspHeight': .12, 'graspOffset': [-.07, 0, 0]}
rack_body = ET.SubElement(world, 'body', name=rack['name'], pos=fmt(printer_pos))
ET.SubElement(rack_body, 'freejoint', name='printed_shelf_joint')
geom(rack_body, 'printed_shelf_geom', 'cylinder', [-.07, 0, .12], [.024, .045], '.21 .64 .60 1', mass='.025', friction='3 .08 .04', condim='6', solref='.004 1', solimp='.98 .99 .001')
for z in (-.12, 0):
    geom(rack_body, f'printed_shelf_deck_{z}', 'box', [0, 0, z], [.20, .30, .008], '.28 .68 .63 1', mass='.055')
for px in (-.18, .18):
    for py in (-.28, .28):
        geom(rack_body, f'printed_shelf_post_{px}_{py}', 'box', [px, py, -.06], [.009, .009, .06], '.21 .58 .54 1', mass='.008')

items = [
    {'name': 'desk_cup', 'label': '咖啡杯', 'kind': 'cup', 'area': 'desk', 'pos': [1.56, -.37, .75], 'size': [.025, .045], 'target': [1.93, -.23, .77], 'color': '.36 .52 .61 1'},
    {'name': 'desk_bottle', 'label': '水瓶', 'kind': 'bottle', 'area': 'desk', 'pos': [1.73, -.02, .75], 'size': [.026, .070], 'target': [1.93, -.03, .77], 'color': '.43 .60 .52 1'},
    {'name': 'desk_toy', 'label': '积木', 'kind': 'block', 'yaw': -.20, 'area': 'desk', 'pos': [1.59, .29, .75], 'size': [.029, .027, .035], 'target': [1.93, .16, .77], 'color': '.76 .43 .25 1'},
    {'name': 'sofa_plush', 'label': '毛绒玩具', 'kind': 'plush', 'area': 'sofa', 'pos': [-2.26, 1.77, .50], 'size': [.040, .065], 'target': [-.16, 1.87, .57], 'color': '.70 .52 .37 1'},
    {'name': 'sofa_remote', 'label': '遥控器', 'kind': 'remote', 'yaw': -.28, 'area': 'sofa', 'pos': [-1.62, 1.64, .50], 'size': [.075, .025, .012], 'target': [0, 1.90, .57], 'color': '.18 .20 .21 1'},
    {'name': 'sofa_book', 'label': '口袋书', 'kind': 'book', 'yaw': .22, 'area': 'sofa', 'pos': [-.96, 1.82, .50], 'size': [.080, .035, .020], 'target': [.15, 2.03, .57], 'color': '.50 .40 .63 1'},
]
for item in items:
    if item['area'] == 'desk':
        item['target'][0] = 2.08
        item['target'][1] += 1.68
        item['target'][2] = .90
    b = ET.SubElement(world, 'body', name=item['name'], pos=fmt(item['pos']), euler=f"0 0 {item.get('yaw', 0)}")
    ET.SubElement(b, 'freejoint', name=item['name'] + '_joint')
    typ = 'box' if len(item['size']) == 3 else 'cylinder'
    h = item['size'][-1]
    item['halfHeight'] = h
    item['graspHeight'] = (.142 if item['kind'] == 'bottle' else .058 if item['kind'] == 'cup' else max(h, .040)) if item['area'] == 'desk' else max(h, .042)
    geom(b, item['name'] + '_geom', typ, [0, 0, h], item['size'], item['color'],
         mass='.12' if item['kind'] != 'remote' else '.06', friction='3 .08 .04', condim='6', solref='.004 1', solimp='.98 .99 .001')
    if item['kind'] == 'bottle':
        geom(b, 'bottle_neck_col', 'cylinder', [0, 0, .151], [.014, .012], item['color'], mass='.012', group='3', friction='3 .08 .04', condim='6', solref='.004 1', solimp='.98 .99 .001')
        geom(b, 'bottle_cap_col', 'cylinder', [0, 0, .167], [.015, .005], item['color'], mass='.005', group='3', friction='3 .08 .04', condim='6', solref='.004 1', solimp='.98 .99 .001')
# Motorized broom holder opens only after bilateral grip confirmation.
for side, label in ((-1, 'left'), (1, 'right')):
    rail = ET.SubElement(world, 'body', name=f'broom_stand_{label}', pos=fmt([.98+side*.032, -.85, .45]))
    ET.SubElement(rail, 'joint', name=f'broom_stand_{label}_joint', type='slide', axis=f'{side} 0 0', range='0 .14', damping='5')
    geom(rail, f'broom_stand_{label}', 'box', [0,0,0], [.004,.045,.035], '.28 .34 .33 1', mass='.15', friction='.5 .005 .001')
    for cheek in (-1,1):
        geom(rail, f'broom_stand_{label}_cheek_{cheek}', 'box', [0,cheek*.029,0], [.024,.004,.035], '.28 .34 .33 1', mass='.03', friction='.5 .005 .001')
    ET.SubElement(root.find('actuator'), 'general', name=f'act_broom_stand_{label}', joint=f'broom_stand_{label}_joint', gainprm='1000', biasprm='0 -1000 -30', biastype='affine', ctrlrange='0 .14', ctrllimited='true', forcerange='-200 200', forcelimited='true')

fixed('broom_stand_post','box',[.98,-1.025,.225],[.018,.018,.225],'.28 .34 .33 1')
fixed('broom_stand_mount','box',[.98,-.965,.45],[.085,.06,.015],'.28 .34 .33 1')

# 扫帚是自由刚体，手柄和刷头都参与碰撞。
broom_pos = [.98, -.85, .026]
broom = ET.SubElement(world, 'body', name='broom', pos=fmt(broom_pos))
ET.SubElement(broom, 'freejoint', name='broom_joint')
geom(broom, 'broom_shaft', 'cylinder', [0, 0, .57], [.012, .54], '.28 .34 .33 1', mass='.13',
     friction='3 .08 .08', condim='6', solref='.004 1', solimp='.98 .99 .001')
geom(broom, 'broom_handle', 'cylinder', [0, 0, 1.075], [.024, .048], '.16 .23 .20 1', mass='.035',
     friction='3 .10 .08', condim='6', solref='.004 1', solimp='.98 .99 .001')
geom(broom, 'broom_head', 'capsule', [0, 0, 0], [.025, .17], '.40 .52 .44 1', mass='.18',
     friction='.25 .003 .0001', condim='3', solref='.010 1', euler='0 1.570796327 0')
ET.SubElement(broom, 'site', name='broom_grip', pos='0 0 1.075', size='.005', rgba='0 0 0 0')
# 纸屑和碎屑有各自的自由关节及质量。
debris = []
for i, (x, y) in enumerate([(.87, -.45), (1.04, -.40), (.94, -.23), (1.09, -.12), (.86, .02), (1.04, .10), (.92, .24), (1.08, .31), (.88, .44), (1.04, .48)]):
    name = f'debris_{i}'
    pos = [x, y, .018]
    b = ET.SubElement(world, 'body', name=name, pos=fmt(pos))
    ET.SubElement(b, 'freejoint', name=name + '_joint')
    if i % 3 == 0:
        geom(b, name + '_geom', 'box', [0, 0, 0], [.022, .015, .006], '.82 .73 .54 1', mass='.003', friction='.24 .001 .0001')
    else:
        geom(b, name + '_geom', 'sphere', [0, 0, 0], [.014 + .002 * (i % 2)], '.47 .31 .16 1', mass='.002', friction='.35 .003 .004', condim='6')
    debris.append({'name': name, 'pos': pos})

for g in root.iter('geom'):
    if g.get('name', '').startswith('debris_') or g.get('name') == 'broom_head':
        g.set('solref', '.004 1')
        g.set('solimp', '.995 .999 .001')

# 仅清扫工具在真实双侧接触后启用握持锁紧，其他物品仍纯接触搬运。
eq = ET.SubElement(root, 'equality')
ET.SubElement(eq, 'weld', name='tool_grip_lock', body1='right_gripper_link', body2='broom', active='false', solref='.008 1', torquescale='.6')

ET.indent(root)
manifest = [{'vfs': 'assets/' + e.get('file'), 'url': '/assets/' + e.get('file')} for e in root.iter('mesh')]

# 针对本场景解完整躯干与右臂 IK，左臂保持安全收拢。
xml = ET.tostring(root, encoding='unicode').replace('meshdir="assets"', f'meshdir="{PROJECT_ROOT}/assets"')
m = mujoco.MjModel.from_xml_string(xml)
d = mujoco.MjData(m)
for n, q in HOME_QPOS_BY_JOINT.items():
    d.qpos[m.joint(n).qposadr] = q
names = [f'torso_joint{i}' for i in range(1, 5)] + [f'right_arm_joint{i}' for i in range(1, 8)]
adrs = [int(m.joint(n).qposadr[0]) for n in names]
bounds = np.array([m.joint(n).range for n in names])
site = m.site('grasp_site').id
home = d.qpos[adrs].copy()
x = home.copy()


def solve(point, base, rot=None):
    global x
    for n, q in zip(('base_slide_x', 'base_slide_y', 'base_hinge_z'), base):
        d.qpos[m.joint(n).qposadr] = q
    desired = np.eye(3) if rot is None else rot
    anchor = x.copy()
    # 姿态正则约束避免不必要地扭转躯干；允许弯腰够到沙发坐垫。
    weights = np.array([.018, .018, .018, .004] + [.003] * 7)

    def error(q):
        d.qpos[adrs] = q
        mujoco.mj_forward(m, d)
        r = Rotation.from_matrix(desired.T @ d.site_xmat[site].reshape(3, 3)).as_rotvec()
        return np.r_[9 * (d.site_xpos[site] - point), r, weights * (q - anchor), .025 * (q[:3] - home[:3])]

    result = least_squares(error, x, bounds=(bounds[:, 0] + 1e-4, bounds[:, 1] - 1e-4), max_nfev=1200)
    x = result.x
    error(x)
    dist = np.linalg.norm(d.site_xpos[site] - point)
    angle = np.linalg.norm(Rotation.from_matrix(desired.T @ d.site_xmat[site].reshape(3, 3)).as_rotvec())
    assert dist < .004 and angle < .07, (point, base, dist, angle)
    return {n: float(v) for n, v in zip(names, x)}


plans = {}
for item in items + [rack]:
    x = home.copy()
    p = np.array(item['pos'])
    h = item['graspHeight']
    base = [.92, p[1] - .05, 0] if item['area'] in ('desk', 'printer') else [p[0] - .05, min(p[1] - .70, 1.05), np.pi / 2]
    offset = np.array(item.get('graspOffset', [0, 0, 0]))
    pick = p + [0, 0, h] + offset
    high = pick + [0, 0, .24 if item['area'] in ('desk', 'printer') else .42]
    rotation = Rotation.from_euler('z', item.get('yaw', 0)).as_matrix()
    grip = solve(pick, base, rotation)
    lift_path = [solve(pick + (high - pick) * t, base, rotation) for t in np.linspace(0, 1, 9)[1:]]
    above = lift_path[-1]
    dest = np.array(item['target'])
    dest_base = [1.04 if item['area'] == 'desk' else .92, max(dest[1] - .05, 1.55), 0] if item['area'] in ('desk', 'printer') else [dest[0] - .08, dest[1] - .78, np.pi / 2]
    release_z = dest[2] + h if item['area'] in ('desk', 'printer') else .87
    place_offset = offset + [0, 0, 0]
    above_point = np.array([dest[0], dest[1], max(high[2], release_z + .15)]) + place_offset
    carry_point = high + np.array(dest_base[:2] + [0]) - np.array(base[:2] + [0])
    transfer_path = [solve(carry_point + (above_point - carry_point) * t, dest_base, rotation) for t in np.linspace(0, 1, 13)[1:]]
    place_above = transfer_path[-1]
    lower_point = np.array([dest[0], dest[1], release_z]) + place_offset
    lower_path = [solve(above_point + (lower_point - above_point) * t, dest_base, rotation) for t in np.linspace(0, 1, 9)[1:]]
    place = lower_path[-1]
    item['base'] = base
    item['destBase'] = dest_base
    item['close'] = max(.001, item['size'][0 if len(item['size']) == 2 else 1] - .012)
    plans[item['name']] = {'grasp': grip, 'above': above, 'placeAbove': place_above, 'place': place, 'liftPath': lift_path, 'transferPath': transfer_path, 'lowerPath': lower_path}
    print('IK', item['name'], flush=True)

x = home.copy()
broom_base = [.31, -.85, 0]
broom_grip = [.98, -.85, 1.101]
rot = Rotation.from_euler('y', -np.pi / 2).as_matrix()
broom_grasp = solve(broom_grip, broom_base, rot)
broom_lift = [solve(np.array(broom_grip) + [0, 0, t * .189], broom_base, rot) for t in np.linspace(0, 1, 9)[1:]]
broom_above = broom_lift[-1]
broom_down_path = [solve([.98, -.85, 1.29 - t * .190], broom_base, rot) for t in np.linspace(0, 1, 9)[1:]]
broom_down = broom_down_path[-1]
broom_retreat = [solve([.98 - t * .24, -.85, 1.101], broom_base, rot) for t in np.linspace(0, 1, 9)[1:]]
plans['broom'] = {'retreatPath': broom_retreat, 'grasp': broom_grasp, 'above': broom_above, 'down': broom_down,
                  'liftPath': broom_lift, 'downPath': broom_down_path,
                  'raisePath': list(reversed(broom_down_path[:-1])) + [broom_above]}
config = {'home': HOME_QPOS_BY_JOINT, 'startBase': [0, -.60, 0], 'items': items, 'debris': debris,
          'printer': {'rack': rack, 'printSeconds': 16, 'coolSeconds': 3},
          'plans': plans, 'toolGripAssist': True, 'broom': {'base': broom_base, 'initial': broom_pos, 'grip': broom_grip}}
(OUT / 'home.xml').write_text(ET.tostring(root, encoding='unicode'))
(OUT / 'assets.json').write_text(json.dumps(manifest, indent=2))
(OUT / 'poses.json').write_text(json.dumps(config, indent=2, ensure_ascii=False))
print('Generated lived-in home:', m.nq, 'qpos;', m.ngeom, 'geoms')
