"""Calibrate household grasps from an upright pose and reachable docking positions."""
import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


def calibrate_household_plans(config, xml):
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    names = [f'torso_joint{i}' for i in range(1, 5)] + [f'right_arm_joint{i}' for i in range(1, 8)]
    addresses = [int(model.joint(n).qposadr[0]) for n in names]
    bounds = np.array([model.joint(n).range for n in names])
    site = model.site('grasp_site').id
    for name, value in config['home'].items():
        data.qpos[model.joint(name).qposadr] = value
    for i in range(1, 5):
        data.qpos[model.joint(f'torso_joint{i}').qposadr] = 0
    for side in ('left', 'right'):
        folded = (.95, .12 if side == 'left' else -.12, 0, -1.25, 0, -.15, 0)
        for i, value in enumerate(folded, 1):
            data.qpos[model.joint(f'{side}_arm_joint{i}').qposadr] = value
    start = data.qpos[addresses].copy()
    for item in [i for i in config['items'] if not i.get('room')] + [config['printer']['rack']]:
        if item['area'] == 'desk':
            item['base'][0] = item['pos'][0] - .70
            item['destBase'][0] = item['target'][0] - .80
            item['destBase'][1] = item['target'][1] - .05
        elif item['area'] == 'printer':
            item['base'][0] = item['pos'][0] - .93
            # Keep the same reach when installing the organiser by its carry handle.
            item['destBase'][0] = item['target'][0] - .93
        if item['area'] in ('desk', 'printer'):
            item['base'][1] = item['pos'][1] - .05
            item['destBase'][1] = item['target'][1] - .05
        # Carried objects must clear the rack's lifting handle, not just its deck.
        item['approachHeight'] = .42 if item['area'] == 'sofa' else .40 if item['area'] == 'desk' else .25
        item['placeClearance'] = .15
        if item['area'] == 'sofa':
            item['releaseClearance'] = .12
        x = start.copy()
        rotation = np.array(item['rotation']).reshape(3, 3) if 'rotation' in item else Rotation.from_euler('z', item.get('yaw', 0)).as_matrix()

        def solve(point, base):
            nonlocal x
            for name, value in zip(('base_slide_x', 'base_slide_y', 'base_hinge_z'), base):
                data.qpos[model.joint(name).qposadr] = value
            anchor = x.copy()

            def error(q):
                data.qpos[addresses] = q
                mujoco.mj_fwdPosition(model, data)
                angle = Rotation.from_matrix(rotation.T @ data.site_xmat[site].reshape(3, 3)).as_rotvec()
                return np.r_[9 * (data.site_xpos[site] - point), angle, .02 * (q - anchor), .09 * q[:4]]

            result = least_squares(error, x, bounds=(bounds[:, 0] + .001, bounds[:, 1] - .001), max_nfev=700)
            x = result.x
            residual = error(x)
            distance, angle = np.linalg.norm(residual[:3]) / 9, np.linalg.norm(residual[3:6])
            if distance >= .004 or angle >= .07:
                raise ValueError(f"Unreachable household grasp: {item['name']}: {distance:.4f} m, {angle:.4f} rad")
            return dict(zip(names, map(float, x)))

        offset = np.array(item.get('graspOffset', [0, 0, 0]))
        pick = np.array(item['pos']) + offset + [0, 0, item['graspHeight']]
        place = np.array(item['target']) + offset + [0, 0, item['graspHeight']]
        if item['area'] == 'sofa':
            # Match the runtime's small release clearance above the basket floor.
            place[2] += item['releaseClearance']
        config['plans'][item['name']] = {
            'grasp': solve(pick, item['base']),
            'above': solve(pick + np.array(item.get('approachOffset', [0, 0, item['approachHeight']])), item['base']),
            'placeAbove': solve(place + [0, 0, item['placeClearance']], item['destBase']),
            'place': solve(place, item['destBase']),
        }
        print('Upright IK', item['name'], flush=True)
