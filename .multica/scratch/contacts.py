from pathlib import Path
import mujoco, numpy as np
root = Path.cwd()
xml = (root / 'web/model/home.xml').read_text().replace('meshdir="assets"', f'meshdir="{root}/assets"')
m = mujoco.MjModel.from_xml_string(xml)
d = mujoco.MjData(m)
print('nkey', m.nkey, [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_KEY, i) for i in range(m.nkey)])
if m.nkey:
    mujoco.mj_resetDataKeyframe(m, d, 0)
mujoco.mj_forward(m, d)
def nm(t, i): return mujoco.mj_id2name(m, t, i) or f'#{i}'
rows = []
for i in range(d.ncon):
    c = d.contact[i]
    if c.dist < -0.001:
        g1, g2 = c.geom1, c.geom2
        b1 = nm(mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g1]); b2 = nm(mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g2])
        rows.append((c.dist, nm(mujoco.mjtObj.mjOBJ_GEOM, g1), b1, nm(mujoco.mjtObj.mjOBJ_GEOM, g2), b2, c.pos[2]))
rows.sort()
for r in rows[:60]:
    print(f'{r[0]*1000:8.1f} mm  {r[1]:<28}({r[2]})  <->  {r[3]:<28}({r[4]})  z={r[5]:.3f}')
print('penetrating contacts at keyframe:', len(rows))
print('warnings:', d.warning)
