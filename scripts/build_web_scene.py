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
from home_layout import build_layout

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
left_hand = next(b for b in robot.iter('body') if b.get('name') == 'left_gripper_link')
ET.SubElement(left_hand, 'site', name='left_grasp_site', pos='0 0 -0.0369')
for actuator in robot.iter('general'):
    if actuator.get('name') == 'act_base_slide_x':
        actuator.set('ctrlrange', '-3.2 13.9')
    if actuator.get('name') == 'act_base_slide_y':
        actuator.set('ctrlrange', '-4.5 10.8')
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


# 16.6 × 14.7 m 三房一厅一厨两卫，家具和通道保持米制比例。
fixed('floor', 'plane', [5.3, 3.15, 0], [8.35, 7.4, .1], '.70 .58 .43 1', friction='.4 .005 .0001')
layout = build_layout(fixed)
# 沙发面向房间，坐垫顶高 0.50 m。
fixed('sofa_plinth', 'box', [-1.65, 1.84, .09], [1.08, .38, .07], '.23 .27 .25 1')
fixed('sofa_base', 'box', [-1.65, 1.84, .30], [1.08, .38, .14], '.50 .59 .55 1')
fixed('sofa_back', 'box', [-1.65, 2.35, .67], [1.08, .12, .40], '.46 .55 .51 1')
for i, x in enumerate((-2.84, -.46)):
    fixed(f'sofa_arm_{i}', 'box', [x, 1.84, .54], [.11, .40, .27], '.46 .55 .51 1')
for i, x in enumerate((-2.30, -1.64, -.98)):
    fixed(f'sofa_cushion_{i}', 'box', [x, 1.84, .47], [.315, .36, .03], '.57 .65 .60 1')
# 餐桌有真实桌腿，避免把桌下全部封成实体。
fixed('table_top', 'box', [2.0, -.1, .725], [.65, .50, .025], '.59 .39 .22 1')
for x in (1.44, 2.56):
    for y in (-.49, .29):
        fixed(f'table_leg_{x}_{y}', 'box', [x, y, .35], [.035, .035, .35], '.29 .22 .16 1')
# 沙发旁边的边几和收纳篮；篮底是放置判据对应的物理表面。
fixed('side_table_top', 'box', [.0, 1.96, .505], [.33, .33, .025], '.48 .32 .20 1')
for x in (-.27, .27):
    for y in (1.69, 2.23):
        fixed(f'side_table_leg_{x}_{y}', 'box', [x, y, .24], [.025, .025, .24], '.23 .20 .15 1')
fixed('basket_bottom', 'box', [0, 1.96, .55], [.28, .27, .02], '.57 .43 .27 1')
for name, pos, size in [('basket_left', [-.28, 1.96, .67], [.018, .27, .10]),
                        ('basket_right', [.28, 1.96, .67], [.018, .27, .10]),
                        ('basket_back', [0, 2.23, .67], [.262, .018, .10]),
                        ('basket_front', [0, 1.69, .67], [.262, .018, .10])]:
    fixed(name, 'box', pos, size, '.64 .50 .32 1')
# 桌面收纳托盘：四边围栏的木色托盘（开口朝向曾让它远看像簸箕，故补齐围栏并换色区分）。
fixed('tray_bottom', 'box', [1.98, -.03, .760], [.20, .30, .01], '.48 .32 .20 1')
for name, pos, size in [('tray_back', [2.18, -.03, .793], [.009, .30, .023]),
                        ('tray_front', [1.78, -.03, .793], [.009, .30, .023]),
                        ('tray_left', [1.98, -.33, .793], [.191, .009, .023]),
                        ('tray_right', [1.98, .27, .793], [.191, .009, .023])]:
    fixed(name, 'box', pos, size, '.55 .38 .24 1')
# 餐桌向前移 40 cm，给收纳台与餐桌之间留出 1.25 m 通行空间。
for g in world.findall('geom'):
    if g.get('name','').startswith(('table_', 'tray_')):
        p=list(map(float,g.get('pos').split()));p[1]-=.4;g.set('pos',fmt(p))
# 茶几在沙发侧面，保持抓取前方通道畅通。
fixed('coffee_top', 'box', [-2.0, -.35, .39], [.65, .34, .025], '.54 .34 .18 1')
for x in (-2.48, -1.52):
    fixed(f'coffee_leg_{x}', 'box', [x, -.35, .18], [.035, .25, .18], '.26 .21 .17 1')
fixed('rug', 'box', [-1.80, -.35, .006], [1.15, .74, .006], '.73 .72 .63 1', contype='0', conaffinity='0')
fixed('cabinet_body', 'box', [2.54, 2.45, .44], [.72, .30, .40], '.53 .35 .20 1')
fixed('cabinet_top', 'box', [2.54, 2.45, .865], [.75, .33, .025], '.57 .39 .22 1')
# 电视柜与电视正对沙发，构成完整的客厅起居面。
fixed('tv_cabinet', 'box', [-2.0, -1.90, .27], [.60, .25, .17], '.50 .36 .22 1')
fixed('tv_cabinet_kick', 'box', [-2.0, -1.90, .04], [.54, .21, .04], '.32 .26 .20 1')
for dx in (-.15, .15):
    fixed(f'tv_cabinet_door_{dx}', 'box', [-2.0 + dx, -1.644, .24], [.28, .004, .19], '.55 .41 .26 1', contype='0', conaffinity='0')
fixed('tv_stand', 'box', [-2.0, -1.92, .46], [.08, .06, .015], '.15 .15 .16 1', contype='0', conaffinity='0')
fixed('tv_frame', 'box', [-2.0, -1.93, .73], [.42, .018, .26], '.10 .11 .12 1', contype='0', conaffinity='0')
fixed('tv_screen', 'box', [-2.0, -1.908, .73], [.40, .004, .24], '.16 .22 .26 1', contype='0', conaffinity='0')
# 沙发西侧落地灯与角落盆栽，填补空角（盆栽盆实体，叶冠为装饰）。
fixed('floor_lamp_base', 'cylinder', [-2.62, 2.52, .015], [.11, .015], '.25 .27 .28 1', contype='0', conaffinity='0')
fixed('floor_lamp_pole', 'cylinder', [-2.62, 2.52, .70], [.012, .685], '.25 .27 .28 1', contype='0', conaffinity='0')
fixed('floor_lamp_shade', 'cylinder', [-2.62, 2.52, 1.42], [.14, .16], '.88 .82 .68 1', contype='0', conaffinity='0')
fixed('plant_pot', 'cylinder', [-2.70, -2.55, .10], [.12, .10], '.72 .44 .30 1')
fixed('plant_soil', 'cylinder', [-2.70, -2.55, .205], [.105, .005], '.30 .22 .16 1', contype='0', conaffinity='0')
fixed('plant_foliage_a', 'sphere', [-2.70, -2.55, .40], [.17], '.36 .52 .30 1', contype='0', conaffinity='0')
fixed('plant_foliage_b', 'sphere', [-2.58, -2.44, .32], [.12], '.40 .56 .33 1', contype='0', conaffinity='0')
fixed('plant_foliage_c', 'sphere', [-2.80, -2.62, .32], [.11], '.33 .48 .28 1', contype='0', conaffinity='0')
# 沙发上方墙面挂画与餐桌花瓶（纯装饰）。
fixed('art_frame_a', 'box', [-1.65, 2.786, 1.35], [.55, .008, .34], '.45 .35 .25 1', contype='0', conaffinity='0')
fixed('art_inner_a', 'box', [-1.65, 2.778, 1.35], [.51, .004, .30], '.78 .72 .60 1', contype='0', conaffinity='0')
fixed('art_frame_b', 'box', [.9, 2.786, 1.25], [.22, .008, .28], '.45 .35 .25 1', contype='0', conaffinity='0')
fixed('art_inner_b', 'box', [.9, 2.778, 1.25], [.18, .004, .24], '.62 .70 .66 1', contype='0', conaffinity='0')
fixed('table_vase', 'cylinder', [2.32, -.18, .775], [.032, .055], '.60 .66 .68 1', contype='0', conaffinity='0')
fixed('table_vase_bloom', 'sphere', [2.32, -.18, .86], [.055], '.70 .48 .42 1', contype='0', conaffinity='0')
# 家用长柄簸箕：外宽 28 cm、深 25 cm、挡边 4 cm，柜旁固定收纳位。
# 工具区的簸箕是自由刚体，由夹爪搬运。
dustpan_storage = [.2, -3.3, 0]
dustpan_work = [1.0, .75, 0]
dustpan = ET.SubElement(world, 'body', name='dustpan', pos=fmt(dustpan_storage))
ET.SubElement(dustpan, 'freejoint', name='dustpan_joint')
def pan(name, pos, size, **kwargs):
    kwargs.setdefault('mass', '.03')
    return geom(dustpan, 'dustpan_' + name, 'box', pos, size, '.22 .33 .34 1',
                solref='.004 1', solimp='.995 .999 .001', **kwargs)
pan('ramp', [0, -.075, .005], [.128, .05, .002], euler='.06 0 0', friction='.65 .005 .0001')
pan('base', [0, .05, .006], [.128, .075, .004])
for side in (-1, 1):
    pan('side_' + str(side), [side * .134, 0, .022], [.006, .125, .020])
pan('back', [0, .119, .022], [.14, .006, .020])
# Rubber feet keep a household plastic dustpan steady without fixing it to the world.
for x in (-.105,.105):
    for y in (-.08,.08):
        geom(dustpan,f'dustpan_foot_{x}_{y}','cylinder',[x,y,.001],[.012,.001],'.12 .15 .14 1',mass='.03',friction='8 .15 .06',condim='6',solref='.004 1')
geom(dustpan, 'dustpan_handle', 'cylinder', [0, .303, .46], [.009, .451], '.28 .34 .33 1', mass='.02', quat='0.97298 -0.23089 0 0')
geom(dustpan, 'dustpan_grip', 'cylinder', [0, .503, .87], [.024, .045], '.16 .23 .20 1', mass='.015', friction='4 .15 .06', condim='6', priority='1', solref='.002 1', solimp='.995 .999 .001')
fixed('cleaning_dock', 'box', [.2, -3.3, .001], [.20, .175, .001], '.28 .44 .38 1', contype='0', conaffinity='0')

# 大型封闭式 FDM 打印机，前方留出机器人取件通道。
printer_pos = [1.98, -1.95, .89]
fixed('printer_plinth', 'box', [1.98, -1.95, .325], [.55, .47, .325], '.13 .18 .21 1')
fixed('printer_bed', 'box', [1.98, -1.95, .70], [.48, .40, .05], '.22 .28 .30 1')
for px in (2.49,):
    for py in (-2.38, -1.52):
        fixed(f'printer_column_{px}_{py}', 'box', [px, py, 1.325], [.035, .035, .525], '.16 .23 .27 1')
fixed('printer_header', 'box', [1.98, -1.95, 1.895], [.55, .47, .045], '.19 .27 .30 1')
fixed('printer_rail', 'box', [1.98, -1.95, 1.30], [.48, .025, .025], '.65 .70 .72 1', contype='0', conaffinity='0')
fixed('printer_screen', 'box', [1.43, -1.96, .99], [.025, .15, .10], '.12 .55 .61 1', contype='0', conaffinity='0')
fixed('printer_spool', 'cylinder', [2.53, -1.96, 1.64], [.14, .05], '.22 .64 .62 1', euler='0 1.5707963 0', contype='0', conaffinity='0')
fixed('shelf_table_top', 'box', [1.98, 1.65, .725], [.40, .40, .025], '.59 .39 .22 1')
for px in (1.65, 2.31):
    for py in (1.32, 1.98):
        fixed(f'shelf_table_leg_{px}_{py}', 'box', [px, py, .35], [.025, .025, .35], '.29 .22 .16 1')
rack = {'name': 'printed_shelf', 'label': '双层置物架', 'area': 'printer',
        'pos': printer_pos, 'target': [1.98, 1.65, .878], 'size': [.024, .045],
        'graspHeight': .12, 'graspOffset': [-.07, 0, 0]}
rack_body = ET.SubElement(world, 'body', name=rack['name'], pos=fmt(printer_pos))
ET.SubElement(rack_body, 'freejoint', name='printed_shelf_joint')
geom(rack_body, 'printed_shelf_geom', 'cylinder', [-.07, 0, .12], [.024, .045], '.21 .64 .60 1', mass='.025', friction='3 .08 .04', condim='6', priority='1', solref='.002 1', solimp='.995 .999 .001')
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
items += layout['chores']
for item in items:
    if item['area'] == 'desk':
        item['pos'][1] -= .4
        item['target'][0] = 2.08
        item['target'][1] += 1.68
        item['target'][2] = .90
    b = ET.SubElement(world, 'body', name=item['name'], pos=fmt(item['pos']), euler=f"0 0 {item.get('yaw', 0)}")
    ET.SubElement(b, 'freejoint', name=item['name'] + '_joint')
    typ = 'box' if len(item['size']) == 3 else 'cylinder'
    h = item['size'][-1]
    item['halfHeight'] = h
    item['graspHeight'] = (.142 if item['kind'] == 'bottle' else .058 if item['kind'] == 'cup' else max(h, .040)) if item['area'] == 'desk' or item.get('room') else max(h, .042)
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
fixed('broom_stand_mount','box',[.98,-.965,.465],[.085,.06,.015],'.28 .34 .33 1')

# 扫帚是自由刚体，手柄和刷头都参与碰撞。
broom_pos = [-1.5, -3.3, .026]
for node in list(world):
    if node.get('name','').startswith('broom_stand_'):
        p=list(map(float,node.get('pos','0 0 0').split()));p[0]-=2.48;p[1]-=2.45;node.set('pos',fmt(p))
broom = ET.SubElement(world, 'body', name='broom', pos=fmt(broom_pos))
ET.SubElement(broom, 'freejoint', name='broom_joint')
geom(broom, 'broom_shaft', 'cylinder', [0, 0, .57], [.012, .54], '.28 .34 .33 1', mass='.13',
     friction='3 .08 .08', condim='6', solref='.004 1', solimp='.98 .99 .001')
geom(broom, 'broom_handle', 'cylinder', [0, 0, 1.075], [.024, .048], '.16 .23 .20 1', mass='.035',
     friction='3 .10 .08', condim='6', solref='.004 1', solimp='.98 .99 .001')
geom(broom, 'broom_head', 'box', [0, 0, 0], [.12, .02, .025], '.40 .52 .44 1', mass='.18',
     friction='.25 .003 .0001', condim='3', solref='.010 1')
ET.SubElement(broom, 'site', name='broom_support', pos='0 0 .78', size='.005', rgba='0 0 0 0')
ET.SubElement(broom, 'site', name='broom_grip', pos='0 0 1.075', size='.005', rgba='0 0 0 0')
# 纸屑和碎屑有各自的自由关节及质量。
debris = []
for i, (x, y) in enumerate([(.87, -.45), (1.04, -.40), (.94, -.23), (1.09, -.12), (.86, .02), (1.04, .10), (.92, .24), (1.08, .31), (.88, .44), (1.04, .48)]):
    name = f'debris_{i}'
    pos = [1.0+(x-.98)*.5, y, .018]
    b = ET.SubElement(world, 'body', name=name, pos=fmt(pos))
    ET.SubElement(b, 'freejoint', name=name + '_joint')
    geom(b, name + '_geom', 'sphere', [0,0,0], [.014+.002*(i%2)], '.82 .73 .54 1' if i%3==0 else '.47 .31 .16 1',mass='.006',friction='.35 .003 .004',condim='6')
    debris.append({'name': name, 'pos': pos})

for g in root.iter('geom'):
    if g.get('name', '').startswith('debris_') or g.get('name') == 'broom_head':
        g.set('solref', '.004 1')
        g.set('solimp', '.995 .999 .001')

# 仅清扫工具在真实双侧接触后启用握持锁紧，其他物品仍纯接触搬运。
eq = ET.SubElement(root, 'equality')
ET.SubElement(eq, 'connect', name='tool_support_lock', body1='left_gripper_link', body2='broom', anchor='0 0 -.0369', active='false', solref='.012 1')
ET.SubElement(eq, 'weld', name='dustpan_grip_lock', body1='right_gripper_link', body2='dustpan', active='false', solref='.002 1', torquescale='1')
ET.SubElement(eq, 'weld', name='tool_grip_lock', body1='right_gripper_link', body2='broom', active='false', solref='.002 1', torquescale='1')

ET.indent(root)
manifest = [{'vfs': 'assets/' + e.get('file'), 'url': '/assets/' + e.get('file')} for e in root.iter('mesh')]

def dual_broom_seed(config):
    """Calibrate the coupled torso and arm seed; execution still uses online IK."""
    xml = ET.tostring(root, encoding='unicode').replace('meshdir="assets"', f'meshdir="{PROJECT_ROOT}/assets"')
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    base_names = ['base_slide_x', 'base_slide_y', 'base_hinge_z']
    for name, value in {**config['home'], **config['plans']['broom']['grasp'],
                        **dict(zip(base_names, config['broom']['base']))}.items():
        data.qpos[model.joint(name).qposadr] = value
    names = [f'torso_joint{i}' for i in range(1, 5)] + [f'{side}_arm_joint{i}' for side in ('right', 'left') for i in range(1, 8)]
    adrs = [int(model.joint(name).qposadr[0]) for name in names]
    bounds = np.array([model.joint(name).range for name in names])
    right, left = model.site('grasp_site').id, model.site('left_grasp_site').id
    upper = np.array(config['broom']['grip'])
    lower = upper - [0, 0, .295]
    rotation = np.array([[0, 0, -1], [0, 1, 0], [1, 0, 0]])
    robot_id=model.body('base_link').id
    hands={model.body('right_gripper_link').id,model.body('left_gripper_link').id}
    robot_bodies=set();hand_bodies=set()
    for body in range(1,model.nbody):
        ancestry=[];parent=body
        while parent>0:
            ancestry.append(parent);parent=model.body_parentid[parent]
        if robot_id in ancestry: robot_bodies.add(body)
        if hands.intersection(ancestry): hand_bodies.add(body)
    def collision_depth():
        depth=0
        for contact in data.contact:
            b1,b2=model.geom_bodyid[contact.geom1],model.geom_bodyid[contact.geom2]
            if (b1 in robot_bodies)==(b2 in robot_bodies): continue
            if b1 in hand_bodies or b2 in hand_bodies: continue
            if model.geom_type[contact.geom1]==0 or model.geom_type[contact.geom2]==0: continue
            depth=max(depth,-contact.dist)
        return depth
    def residual(q):
        data.qpos[adrs] = q
        mujoco.mj_forward(model, data)
        return np.r_[8 * (lower - data.site_xpos[left]),
                     .3 * (rotation - data.site_xmat[left].reshape(3, 3)).ravel(),
                     8 * (upper - data.site_xpos[right]),
                     .3 * (rotation - data.site_xmat[right].reshape(3, 3)).ravel(), .01 * q, 30*collision_depth()]
    rng = np.random.default_rng(4)
    best = None
    for attempt in range(8):
        seed = data.qpos[adrs].copy() if attempt == 0 else rng.uniform(bounds[:, 0] + .001, bounds[:, 1] - .001)
        result = least_squares(residual, seed, bounds=(bounds[:, 0] + .0001, bounds[:, 1] - .0001), max_nfev=500)
        score = np.linalg.norm(residual(result.x))
        if best is None or score < best[0]:
            best = (score, result.x.copy())
    residual(best[1])
    assert max(np.linalg.norm(data.site_xpos[left] - lower), np.linalg.norm(data.site_xpos[right] - upper)) < .004
    config['broom']['dualSeed'] = dict(zip(names, map(float, best[1])))
    config['broom'].pop('leftSeed', None)

def chore_seeds(config):
    xml = ET.tostring(root, encoding='unicode').replace('meshdir="assets"', f'meshdir="{PROJECT_ROOT}/assets"')
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    for n,q in config['home'].items(): d.qpos[m.joint(n).qposadr] = q
    names = [f'torso_joint{i}' for i in range(1,5)] + [f'right_arm_joint{i}' for i in range(1,8)]
    adrs = [int(m.joint(n).qposadr[0]) for n in names]
    bounds = np.array([m.joint(n).range for n in names])
    site = m.site('grasp_site').id
    home = d.qpos[adrs].copy()
    x = home.copy()
    def solve(point, base, rot=None):
        nonlocal x
        for n, q in zip(('base_slide_x', 'base_slide_y', 'base_hinge_z'), base):
            d.qpos[m.joint(n).qposadr] = q
        desired = np.eye(3) if rot is None else rot
        anchor = x.copy()
        # 姿态正则约束避免不必要地扭转躯干；允许弯腰够到沙发坐垫。
        weights = np.array([.04, .04, .04, .04] + [.006] * 7)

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

    item = next(i for i in config['items'] if i.get('room'))
    pick=np.array(item['pos'])+[0,0,item['graspHeight']]
    grasp=solve(pick,item['base'])
    for height in np.linspace(0,.25,9)[1:]: above=solve(pick+[0,0,height],item['base'])
    for item in config['items']:
        if item.get('room'):
            config['plans'][item['name']]={'grasp':grasp,'above':above,'place':grasp,'placeAbove':above}
    x=home.copy()
    point=np.array(dustpan_storage)+[0,.503,.87]
    base=[dustpan_storage[0]-.67,dustpan_storage[1]+.453,0]
    rot=Rotation.from_euler('y',-np.pi/2).as_matrix()
    grasp=solve(point,base,rot)
    for height in np.linspace(0,.25,9)[1:]: above=solve(point+[0,0,height],base,rot)
    config['plans']['dustpan']={'grasp':grasp,'above':above,'place':grasp,'placeAbove':above}

def configure_tools(config):
    config['broom'].update({'initial':broom_pos,'base':[broom_pos[0]-.67,broom_pos[1],0],
                            'grip':[broom_pos[0],broom_pos[1],broom_pos[2]+1.075],
                            'work':[1.0,-.85,.026],'workBase':[.33,-.85,0]})
    config['dustpan']={'name':'dustpan','storage':dustpan_storage,'work':dustpan_work,
                       'innerHalfWidth':.128,'innerDepth':.238,'graspHeight':.87,'graspOffset':[0,.503,0],'rotation':[0,0,-1,0,1,0,1,0,0],
                       'base':[dustpan_storage[0]-.67,dustpan_storage[1]+.453,0],
                       'workBase':[dustpan_work[0]-.67,dustpan_work[1]+.453,0],'close':.013}
    config['toolStation']={'name':'清洁工具区','visit':[-.8,-2.55,0],'bounds':[-1.9,.5,-3.55,-3.05]}

def configure_chores(config):
    config['items'] = [i for i in config['items'] if not i.get('room')]
    for generated in items:
        if not generated.get('room'): continue
        item = dict(generated)
        item['base'] = [item['pos'][0]-.8,item['pos'][1]-.05,0]
        item['destBase'] = [item['target'][0]-.8,item['target'][1]-.05,0]
        item['close'] = .013
        config['items'].append(item)
    chore_seeds(config)

# 几何调整可复用已经生成的抓取轨迹，避免重新求解无关物品 IK。
if '--scene-only' in sys.argv:
    config = json.loads((OUT / 'poses.json').read_text())
    previous=config['printer']['rack']['pos']
    delta=[printer_pos[k]-previous[k] for k in range(3)]
    config['printer']['rack']['base']=[v+delta[k] for k,v in enumerate(config['printer']['rack']['base'])]
    config['printer']['rack']['pos']=printer_pos
    config['printer']['rack']['target']=rack['target']
    config['items'] = [i for i in config['items'] if not i.get('room')]
    for item in config['items']:
        generated=next(i for i in items if i['name']==item['name'])
        delta=[generated['pos'][k]-item['pos'][k] for k in range(3)]
        item['base']=[v+delta[k] for k,v in enumerate(item['base'])]
        item['pos']=generated['pos']

    configure_tools(config)
    configure_chores(config)
    dual_broom_seed(config)
    config['layout'] = layout
    config['debris'] = debris
    (OUT / 'home.xml').write_text(ET.tostring(root, encoding='unicode'))
    (OUT / 'assets.json').write_text(json.dumps(manifest, indent=2))
    (OUT / 'poses.json').write_text(json.dumps(config, indent=2, ensure_ascii=False))
    print('Generated scene; retained existing grasp plans')
    sys.exit(0)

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

    # 求解器偶发停滞在新版 scipy 上：确定性扰动重启，取残差最小解，不通过即报错。
    rng = np.random.default_rng(7)
    best = None
    seed = x.copy()
    for attempt in range(4):
        result = least_squares(error, seed, bounds=(bounds[:, 0] + 1e-4, bounds[:, 1] - 1e-4), max_nfev=1200)
        res = error(result.x)
        score = np.linalg.norm(res)
        if best is None or score < best[0]:
            best = (score, result.x.copy())
        if np.linalg.norm(res[:3]) / 9 < .0035 and np.linalg.norm(res[3:6]) < .06:
            break
        seed = np.clip(anchor + rng.uniform(-.5, .5, len(anchor)), bounds[:, 0] + 1e-3, bounds[:, 1] - 1e-3)
    x = best[1]
    error(x)
    dist = np.linalg.norm(d.site_xpos[site] - point)
    angle = np.linalg.norm(Rotation.from_matrix(desired.T @ d.site_xmat[site].reshape(3, 3)).as_rotvec())
    assert dist < .004 and angle < .07, (point, base, dist, angle)
    return {n: float(v) for n, v in zip(names, x)}


plans = {}
for item in [i for i in items if not i.get('room')] + [rack]:
    x = home.copy()
    p = np.array(item['pos'])
    h = item['graspHeight']
    base = [p[0]-1.06 if item['area']=='printer' else .92, p[1] - .05, 0] if item['area'] in ('desk', 'printer') else [p[0] - .05, min(p[1] - .70, 1.05), np.pi / 2]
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
config = {'layout': layout, 'home': HOME_QPOS_BY_JOINT, 'startBase': [0, -.60, 0], 'items': items, 'debris': debris,
          'printer': {'rack': rack, 'printSeconds': 16, 'coolSeconds': 3},
          'dustpan': {'storage': dustpan_storage, 'work': dustpan_work, 'innerHalfWidth': .128, 'innerDepth': .238},
          'plans': plans, 'toolGripAssist': True, 'broom': {'base': broom_base, 'initial': broom_pos, 'grip': broom_grip}}
configure_tools(config)
configure_chores(config)
dual_broom_seed(config)
(OUT / 'home.xml').write_text(ET.tostring(root, encoding='unicode'))
(OUT / 'assets.json').write_text(json.dumps(manifest, indent=2))
(OUT / 'poses.json').write_text(json.dumps(config, indent=2, ensure_ascii=False))
print('Generated lived-in home:', m.nq, 'qpos;', m.ngeom, 'geoms')
