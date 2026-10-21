#!/usr/bin/env python3
"""Scene audit: per-room screenshots + static-geom AABB interpenetration check."""
import os, sys, json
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

# robot mesh geoms live in group 0 (visual); hide them for clean furniture shots
mujoco.mj_forward(model, data)

renderer = mujoco.Renderer(model, height=768, width=1024)

OUT = PROJECT / 'evidence/scene_audit'
OUT.mkdir(parents=True, exist_ok=True)


def look_at(azimuth, elevation, distance, target, name):
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.azimuth = azimuth
    cam.elevation = elevation
    cam.distance = distance
    cam.lookat[:] = target
    renderer.update_scene(data, cam)
    renderer._scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False
    px = renderer.render()
    from PIL import Image
    Image.fromarray(px).save(OUT / f'{name}.png')
    print('saved', name)


views = {
    'top_whole':   (0, -89, 22, [5.3, 3.1, 0]),
    'living':      (180, -35, 6.5, [0.5, 0.2, 0.4]),
    'kitchen':     (-90, -35, 7, [6.8, -0.7, 0.4]),
    'bath_a':      (-90, -40, 5, [11.4, -2.4, 0.4]),
    'bath_b':      (-90, -40, 5, [11.4, 1.0, 0.4]),
    'bed_a':       (180, -40, 6.5, [-0.25, 7.7, 0.5]),
    'bed_b':       (180, -40, 6.5, [5.25, 7.7, 0.5]),
    'bed_c':       (180, -40, 6.5, [10.8, 7.7, 0.5]),
    'hall':        (0, -35, 8, [5.3, 3.9, 0.3]),
}
for name, (az, el, d, t) in views.items():
    look_at(az, el, d, t, name)

# ---- static-geom AABB overlap audit ----
SKIP_PREFIX = ('floor', 'room_floor', 'hall_floor', 'rug', 'cleaning_dock')
# intentional parent-child nesting pairs (child supported by parent)
ALLOWED = set()
def is_allowed(a, b):
    for pair in (('vanity', 'basin'), ('toilet_pedestal', 'toilet_bowl'), ('toilet_bowl', 'toilet_seat'),
                 ('toilet_bowl', 'toilet_tank'), ('toilet_pedestal', 'toilet_seat'),
                 ('mattress', 'duvet'), ('mattress', 'pillow'),
                 ('frame', 'mattress'), ('frame', 'headboard'), ('mattress', 'headboard'),
                 ('counter', 'worktop'), ('worktop', 'sink'), ('worktop', 'kitchen_hob'),
                 ('cabinet_top', 'tray'), ('side_table_top', 'basket'), ('cabinet_body', 'cabinet_top'),
                 ('plinth', 'sofa_base'), ('sofa_base', 'sofa_cushion'), ('sofa_base', 'sofa_back'),
                 ('sofa_base', 'sofa_arm'), ('sofa_back', 'sofa_arm'), ('shower_tray', 'shower_pipe'),
                 ('shower_tray', 'shower_arm'), ('printer_plinth', 'printer'), ('printer_bed', 'printer_rail'), ('plinth', 'printer_column'),
                 ('desk', 'desk_leg'), ('table_top', 'table_leg'), ('coffee_top', 'coffee_leg'),
                 ('side_table_top', 'side_table_leg'), ('shelf_table_top', 'shelf_table_leg'),
                 ('chore', 'chore'), ('_top', '_leg'), ('_base', '_top'), ('broom_stand', 'broom_stand'),
                 ('baserail', 'cabinet'), ('cabinet', 'worktop'), ('kick', 'counter'), ('wardrobe', 'wardrobe'),
                 ('bed_', 'pillow'), ('duvet', 'pillow'),
                 ('worktop', 'kitchen_tap'), ('desk_top', 'desk_leg'), ('bedroom_desk', 'bedroom_desk_leg'),
                 ('bedside', 'bedside_lamp'), ('_chair_', '_chair_')):
        if pair[0] in a and pair[1] in b or pair[0] in b and pair[1] in a:
            return True
    return False

geoms = []
DECOR = ('door', 'handle', 'seam', 'shade', 'mirror', 'art_', 'towel', 'screen', 'foliage',
         'spout', 'faucet', 'stem', 'glass', 'drain', 'knob', 'bloom', 'vase', 'runner',
         'tv_', 'board', 'kettle', 'soil', 'lamp', 'rug')
def is_decor(name):
    return any(k in name for k in DECOR)

for g in range(model.ngeom):
    name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or f'geom_{g}'
    body = model.geom_bodyid[g]
    if body != 0:            # only world-fixed furniture
        continue
    gtype = model.geom_type[g]
    if gtype == mujoco.mjtGeom.mjGEOM_PLANE:
        continue
    pos = model.geom_pos[g]
    size = model.geom_size[g]
    if gtype == mujoco.mjtGeom.mjGEOM_BOX:
        ext = size.copy()
    elif gtype in (mujoco.mjtGeom.mjGEOM_CYLINDER, mujoco.mjtGeom.mjGEOM_ELLIPSOID):
        ext = np.array([size[0], size[0], size[1]])
    else:
        continue  # hfields etc.
    geoms.append((name, pos - ext, pos + ext))

overlaps = []
for i in range(len(geoms)):
    for j in range(i + 1, len(geoms)):
        n1, lo1, hi1 = geoms[i]
        n2, lo2, hi2 = geoms[j]
        if is_decor(n1) or is_decor(n2):
            continue
        if is_allowed(n1, n2):
            continue
        if any(n1.startswith(p) or n2.startswith(p) for p in SKIP_PREFIX):
            continue
        d = np.minimum(hi1, hi2) - np.maximum(lo1, lo2)
        # Exact support surfaces can differ by a few floating-point ulps.
        if np.all(d > 1e-8):
            overlaps.append((n1, n2, [round(float(x), 4) for x in d]))

print(f'\n=== {len(overlaps)} static-geom AABB overlaps ===')
for n1, n2, d in overlaps:
    vol = d[0] * d[1] * d[2]
    if vol > 1e-6:
        print(f'  {n1}  x  {n2}   depth={d}  vol={vol * 1e6:.1f} cm3')
json.dump([{'a': a, 'b': b, 'depth': d} for a, b, d in overlaps], (OUT / 'overlaps.json').open('w'), indent=1)
print('overlaps.json written')
