#!/usr/bin/env python3
"""沉降标定（R3 方法论，"先测后设"）：位置伺服无前馈，名义 ctrl 与物理稳态差
7-40cm——候选臂型必须在 BASE_PREGRASP 底座上带动力学沉降（真实 PD 伺服收敛），
记录沉降后 grasp_site 实际位姿，作为 swing/pregrasp 选型与 REACH_SITE_OFFSET 的
唯一依据。禁止再用名义 FK 设计值。

用法：python3 scripts/calibrate_settle.py [--probes evidence/selftest/probes_settle.json]
输出：evidence/selftest/settle_calibration.json（每个候选的物理落点/接触/收敛步）
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

from r1pro_demo.render import import_mujoco_with_fallback  # noqa: E402

mujoco = import_mujoco_with_fallback()  # noqa: E402

from r1pro_demo.build_model import build, NamedModel  # noqa: E402
from r1pro_demo import waypoints as W  # noqa: E402

SETTLE_STEPS = 1500           # 3s 模拟时间上限（接触密集组限预算）
CONVERGE_VEL = 0.05           # rad/s：全关节速度收敛阈值（连续 400 步）
STEPS_CHECK = 400


def _in_subtree(model, body_id: int, root: int) -> bool:
    b = int(body_id)
    while b >= 0:
        if b == root:
            return True
        if b == 0:  # worldbody 已是链根，再往上 parentid[0]==0 会死循环
            return False
        b = int(model.body_parentid[b])
    return False


def _subtree_geoms(model, root: int) -> set:
    return {g for g in range(model.ngeom) if _in_subtree(model, model.geom_bodyid[g], root)}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--xml", default=str(PROJECT_ROOT / "models" / "home_scene.xml"))
    parser.add_argument("--probes",
                        default=str(PROJECT_ROOT / "evidence" / "selftest" / "probes_settle.json"))
    parser.add_argument("--out",
                        default=str(PROJECT_ROOT / "evidence" / "selftest" / "settle_calibration.json"))
    args = parser.parse_args()

    model = build(args.xml)
    named = NamedModel(model)
    probes = json.loads(Path(args.probes).read_text(encoding="utf-8"))["probes"]

    base_adr = [named.joint_qpos_adr(j)
                for j in ("base_slide_x", "base_slide_y", "base_hinge_z")]
    base_act = [named.actuator_for_joint(j)
                for j in ("base_slide_x", "base_slide_y", "base_hinge_z")]
    bid5 = named.body_id("body_obj_mug_5")
    mug_geoms = _subtree_geoms(model, bid5)
    arm_geoms = set()
    for bn in ("right_gripper_finger_link1", "right_gripper_finger_link2",
               "right_arm_link6", "right_arm_link7"):
        b = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, bn)
        if b >= 0:
            arm_geoms |= _subtree_geoms(model, b)

    results = []
    print(f"[settle] {'name':24s} {'site(物理)':34s} {'xy距杯心mm':>9s} {'接触':>4s} {'收敛步':>6s}")
    for probe in probes:
        data = mujoco.MjData(model)
        mujoco.mj_resetDataKeyframe(model, data, 0)
        for i, adr in enumerate(base_adr):
            data.qpos[adr] = W.BASE_PREGRASP[i]
        # 关节初始位姿直接设为候选值（标定的是稳态，不是过渡过程）
        for jname, value in probe["joints"].items():
            data.qpos[named.joint_qpos_adr(jname)] = float(value)
        # ctrl = 候选目标（伺服目标恒定）；底座 hold；指开合按候选口径（缺省 OPEN）
        for jname, value in probe["joints"].items():
            data.ctrl[named.actuator_for_joint(jname)] = float(value)
        grip_targets = W.GRIPPER_OPEN if probe.get("gripper", "open") == "open" else W.GRIPPER_CLOSED
        for jname, value in grip_targets.items():
            data.ctrl[named.actuator_for_joint(jname)] = value
        for i, act in enumerate(base_act):
            data.ctrl[act] = W.BASE_PREGRASP[i]
        mujoco.mj_forward(model, data)

        cup0 = data.xpos[bid5].copy()
        converged = SETTLE_STEPS
        vel_ok_since = 0
        in_contact = False
        for step in range(SETTLE_STEPS):
            mujoco.mj_step(model, data)
            if step % 25:
                continue
            vel = float(np.abs(data.qvel).max())
            vel_ok_since = vel_ok_since + 20 if vel < CONVERGE_VEL else 0
            if vel_ok_since >= STEPS_CHECK:
                converged = step + 1
                break
        mujoco.mj_forward(model, data)

        site = data.site_xpos[named.site_id("grasp_site")].copy()
        jaw = data.site_xmat[named.site_id("grasp_site")].reshape(3, 3)[:, 1]
        cup = data.xpos[bid5].copy()
        xy_res = float(np.linalg.norm(site[:2] - cup[:2]))
        cup_shift = float(np.linalg.norm(cup[:3] - cup0[:3]))
        for i in range(data.ncon):
            con = data.contact[i]
            pair = {int(con.geom1), int(con.geom2)}
            if pair & mug_geoms and pair & arm_geoms and con.efc_address >= 0:
                in_contact = True
                break

        settled_joints = {
            jname: round(float(data.qpos[named.joint_qpos_adr(jname)]), 4)
            for jname in probe["joints"]
        }
        results.append({
            "name": probe["name"],
            "joints": probe["joints"],
            "settled_joints": settled_joints,
            "site_settled": [round(float(v), 4) for v in site],
            "jaw_settled": [round(float(v), 3) for v in jaw],
            "cup_pos": [round(float(v), 4) for v in cup],
            "cup_shift_mm": round(cup_shift * 1000, 2),
            "xy_residual_mm": round(xy_res * 1000, 2),
            "contact_during_settle": bool(in_contact),
            "converged_step": converged,
        })
        print(f"[settle] {probe['name']:24s} "
              f"[{site[0]:+.4f} {site[1]:+.4f} {site[2]:+.4f}] {xy_res * 1000:9.1f} "
              f"{'是' if in_contact else '否':>4s} {converged:6d} 杯移{cup_shift * 1000:.1f}mm "
              f"jaw=({jaw[0]:+.2f},{jaw[1]:+.2f},{jaw[2]:+.2f})")

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps({"base": list(W.BASE_PREGRASP), "results": results},
                              ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"[settle] 明细已写 {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
