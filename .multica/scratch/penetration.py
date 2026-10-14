import sys
from pathlib import Path
import mujoco, numpy as np
root = Path.cwd()
xml = (root / 'web/model/home.xml').read_text().replace('meshdir="assets"', f'meshdir="{root}/assets"')
m = mujoco.MjModel.from_xml_string(xml)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
def body_of(g): return mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) or ''
def gname(g): return mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or f'geom{g}'
# static geoms (world body or non-moving bodies) that take part in collision
static = [g for g in range(m.ngeom) if m.body_weldid[m.geom_bodyid[g]] == 0 and m.geom_type[g] != mujoco.mjtGeom.mjGEOM_PLANE
          and (m.geom_contype[g] or m.geom_conaffinity[g]) and m.geom_group[g] != 3]
print('static collidable geoms', len(static))
out = []
fromto = np.zeros(6)
for i, a in enumerate(static):
    for b in static[i+1:]:
        if m.geom_bodyid[a] == m.geom_bodyid[b] and m.geom_bodyid[a] != 0: continue
        dist = mujoco.mj_geomDistance(m, d, a, b, 0.05, fromto)
        if dist < -0.002:
            out.append((dist, gname(a), body_of(a), gname(b), body_of(b)))
out.sort()
for r in out[:int(sys.argv[1]) if len(sys.argv) > 1 else 80]:
    print(f'{r[0]*1000:8.1f} mm  {r[1]:<32} ({r[2]})  <->  {r[3]:<32} ({r[4]})')
print('total static penetrating pairs (>2mm):', len(out))
