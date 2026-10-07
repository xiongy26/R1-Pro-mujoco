#!/usr/bin/env python3
"""对照原始 URDF 检查两个场景的全部机器人网格变换（无需 GL）。"""
from pathlib import Path
import sys

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from export_robot_xml import HOME_QPOS_BY_JOINT, PROJECT_ROOT, URDF_PATH


def mesh_transforms(model, pose):
    data = mujoco.MjData(model)
    for name, value in pose.items():
        data.qpos[model.joint(name).qposadr] = value
    mujoco.mj_forward(model, data)
    return {
        model.mesh(int(model.geom_dataid[i])).name:
        (data.geom_xpos[i].copy(), data.geom_xmat[i].copy())
        for i in range(model.ngeom)
        if model.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH
    }


def main():
    reference = mujoco.MjModel.from_xml_path(str(URDF_PATH))
    poses = {
        "zero": dict.fromkeys(HOME_QPOS_BY_JOINT, 0.0),
        "home": HOME_QPOS_BY_JOINT,
        "half_home": {name: value * 0.5 for name, value in HOME_QPOS_BY_JOINT.items()},
    }
    for scene in ("robot_only.xml", "home_scene.xml"):
        model = mujoco.MjModel.from_xml_path(str(PROJECT_ROOT / "models" / scene))
        for label, pose in poses.items():
            expected = mesh_transforms(reference, pose)
            actual = mesh_transforms(model, pose)
            assert len(expected) == 68, "Unexpected reference mesh inventory"
            max_pos = max_rot = 0.0
            for name, (pos, rot) in expected.items():
                actual_pos, actual_rot = actual[name]
                # 项目有意将平面底座抬高 2 cm；其余变换应与 URDF 一致。
                pos_error = np.max(np.abs(actual_pos - pos - [0, 0, 0.02]))
                rot_error = np.max(np.abs(actual_rot - rot))
                assert pos_error < 1e-6, (scene, label, name, "position", pos_error)
                assert rot_error < 2e-6, (scene, label, name, "rotation", rot_error)
                max_pos = max(max_pos, pos_error)
                max_rot = max(max_rot, rot_error)
            print(f"PASS {scene} {label}: {len(expected)} meshes, "
                  f"position error={max_pos:.3g} m, rotation error={max_rot:.3g}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
