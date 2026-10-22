#!/usr/bin/env python3
"""Check the laundry appliance's orientation and usable loading space."""
from pathlib import Path
import json
import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
xml = (ROOT / 'web/model/home.xml').read_text().replace('meshdir="assets"', f'meshdir="{ROOT}/assets"')
model = mujoco.MjModel.from_xml_string(xml)
data = mujoco.MjData(model)
mujoco.mj_forward(model, data)
washer = model.geom('balcony_washer').id
glass = model.geom('balcony_washer_glass').id
front = data.geom_xpos[glass, :2] - data.geom_xpos[washer, :2]
front /= np.linalg.norm(front)
assert front[0] < -.99, 'Loading door must face the balcony aisle, away from the end wall'

# Free floor space for opening the door, crouching, and holding a laundry basket.
loading = np.array([2.4, 3.6, -3.95, -3.05])
blockers = []
for geom in range(model.ngeom):
    if model.geom_bodyid[geom] != 0 or model.geom_type[geom] != mujoco.mjtGeom.mjGEOM_BOX:
        continue
    pos = data.geom_xpos[geom]
    ext = np.abs(data.geom_xmat[geom].reshape(3, 3)) @ model.geom_size[geom]
    if pos[2] + ext[2] < .08 or pos[2] - ext[2] > 1.9:
        continue
    name = model.geom(geom).name
    if not model.geom_contype[geom] and not name.startswith(('balcony_shirt', 'balcony_towel', 'balcony_trousers')):
        continue
    if (pos[0] + ext[0] > loading[0] and pos[0] - ext[0] < loading[1]
            and pos[1] + ext[1] > loading[2] and pos[1] - ext[1] < loading[3]):
        blockers.append(name)
assert not blockers, f'Loading area blocked by: {blockers}'
ext = np.abs(data.geom_xmat[washer].reshape(3, 3)) @ model.geom_size[washer]
back_gap = 4.34 - (data.geom_xpos[washer, 0] + ext[0])
assert .04 <= back_gap <= .12, f'Unexpected clearance behind washer: {back_gap}'
print(json.dumps({'door_direction': front.tolist(), 'loading_area_m': loading.tolist(),
                  'loading_area_blockers': blockers, 'rear_gap_m': round(float(back_gap), 3)}, indent=2))
print('PASS: washer faces aisle; loading and standing area clear; drying clothes outside loading area')
