#!/usr/bin/env python3
"""接近路径执行器干跑自证（R1，物理可信口径）：用真实 JointWaypointExecutor 在
sim 里按运行时序执行 swing -> descend（真实 PD 伺服动力学），断言：
  1. 全程零杯接触（cup × 爪/腕前段，无任何活跃 efc 接触）；
  2. 杯位移 < 5mm；
  3. 终点过三道门：底座世界系位姿（BASE_PREGRASP 容差）、site xy 距杯心
     （<=20mm）、site z 落在沉降标定值 REACH_SITE_OFFSET.z ± REACH_SITE_TOL。

自证结果写 evidence/selftest/dry_run.json（Q4 纪律：不混官方取证目录）。
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

from r1pro_demo.render import import_mujoco_with_fallback  # noqa: E402

mujoco = import_mujoco_with_fallback()  # noqa: E402

from r1pro_demo.build_model import NamedModel, build  # noqa: E402
from r1pro_demo.controller import JointWaypointExecutor  # noqa: E402
from r1pro_demo import waypoints as W  # noqa: E402

TOTAL_STEPS_CAP = 16000       # 32s 上限（lift 1.5s + traverse 2.5s + descend 3s + 稳定收敛）
CUP_SHIFT_TOL_MM = 5.0        # 杯位移 < 5mm


def _in_subtree(model, body_id: int, root: int) -> bool:
    b = int(body_id)
    while b >= 0:
        if b == root:
            return True
        if b == 0:  # worldbody 已是链根，parentid[0]==0 会死循环
            return False
        b = int(model.body_parentid[b])
    return False


def main() -> int:
    model = build(PROJECT_ROOT / "models" / "home_scene.xml")
    named = NamedModel(model)
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    for jname, val in zip(("base_slide_x", "base_slide_y", "base_hinge_z"), W.BASE_PREGRASP):
        data.qpos[named.joint_qpos_adr(jname)] = val
    mujoco.mj_forward(model, data)

    bid5 = named.body_id("body_obj_mug_5")
    mug_geoms = {g for g in range(model.ngeom) if _in_subtree(model, model.geom_bodyid[g], bid5)}
    arm_geoms = set()
    for bn in ("right_gripper_finger_link1", "right_gripper_finger_link2",
               "right_arm_link6", "right_arm_link7"):
        b = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, bn)
        if b >= 0:
            arm_geoms |= {g for g in range(model.ngeom)
                          if _in_subtree(model, model.geom_bodyid[g], b)}
    cup0 = data.xpos[bid5].copy()

    # 真实时序干跑：swing（含张爪）-> descend（与 statemachine 的 REACH 相位机同参数）
    lift_exec = JointWaypointExecutor(model, named, W.STAGE_DURATION["REACH_LIFT"])
    lift_exec.start(data, {**W.ARM_LIFT_PREP, **W.GRIPPER_OPEN})
    swing_exec = JointWaypointExecutor(model, named, W.STAGE_DURATION["REACH_TRAVERSE"])
    swing_exec.start(data, W.ARM_SWING)
    desc_exec = JointWaypointExecutor(model, named, W.STAGE_DURATION["REACH_DESCEND"])
    desc_exec.start(data, W.ARM_PREGRASP)

    phase = "lift"
    first_contact_t = None
    cup_max_shift = 0.0
    timeline = []

    base_act = [named.actuator_for_joint(j)
                for j in ("base_slide_x", "base_slide_y", "base_hinge_z")]

    def hold_base() -> None:
        # 与运行时 _hold_base 同口径（y 前馈 +25mm）
        vals = (W.BASE_PREGRASP[0], W.BASE_PREGRASP[1] + W.BASE_HOLD_Y_FEEDFORWARD,
                W.BASE_PREGRASP[2])
        for i, act in enumerate(base_act):
            data.ctrl[act] = vals[i]

    for _step in range(TOTAL_STEPS_CAP):
        hold_base()
        if phase == "lift":
            if lift_exec.step(data):
                # 速度门稳定后进横移段（与 statemachine 一致）
                vel_ok = 0
                for _ in range(1500):
                    hold_base()
                    mujoco.mj_step(model, data)
                    vel = max(abs(float(data.qvel[d])) for d in range(model.nv))
                    vel_ok = vel_ok + 1 if vel < W.ARM_SETTLE_VEL else 0
                    if vel_ok >= 200:
                        break
                phase = "swing"
                timeline.append({"t": round(float(data.time), 3), "event": "lift_done",
                                 "site": [round(float(v), 4) for v in
                                          data.site_xpos[named.site_id("grasp_site")]]})
        elif phase == "swing":
            if swing_exec.step(data):
                vel_ok = 0
                for _ in range(1500):
                    hold_base()
                    mujoco.mj_step(model, data)
                    vel = max(abs(float(data.qvel[d])) for d in range(model.nv))
                    vel_ok = vel_ok + 1 if vel < W.ARM_SETTLE_VEL else 0
                    if vel_ok >= 200:
                        break
                phase = "descend"
                timeline.append({"t": round(float(data.time), 3), "event": "swing_done",
                                 "site": [round(float(v), 4) for v in
                                          data.site_xpos[named.site_id("grasp_site")]]})
        elif phase == "descend":
            if desc_exec.step(data):
                timeline.append({"t": round(float(data.time), 3), "event": "descend_done",
                                 "site": [round(float(v), 4) for v in
                                          data.site_xpos[named.site_id("grasp_site")]]})
                # 稳定保持窗（与运行的速度门收敛口径一致，上限 1.5s）
                hold_since = 0
                for _ in range(750):
                    hold_base()
                    mujoco.mj_step(model, data)
                    vel = max(abs(float(data.qvel[d])) for d in range(model.nv))
                    hold_since = hold_since + 1 if vel < W.ARM_SETTLE_VEL else 0
                    if hold_since >= 200:
                        break
                break
        mujoco.mj_step(model, data)
        if _step % 2000 == 0:
            print(f"[dryrun] step {_step} t={data.time:.2f} phase={phase} "
                  f"ncon={data.ncon}", flush=True)

        for i in range(data.ncon):
            con = data.contact[i]
            pair = {int(con.geom1), int(con.geom2)}
            if (pair & mug_geoms and pair & arm_geoms and con.efc_address >= 0
                    and first_contact_t is None):
                first_contact_t = float(data.time)
                g1n = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, int(con.geom1))
                g2n = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, int(con.geom2))
                print(f"[dryrun] 首触 t={first_contact_t:.3f} phase={phase} "
                      f"pair=({g1n},{g2n}) pos={con.pos.round(4).tolist()} "
                      f"dist={con.dist:.5f}", flush=True)
        cup_max_shift = max(cup_max_shift,
                            float(np.linalg.norm(data.xpos[bid5] - cup0)))

    site = data.site_xpos[named.site_id("grasp_site")].copy()
    cup = data.xpos[bid5].copy()
    pose = [float(data.qpos[named.joint_qpos_adr(j)])
            for j in ("base_slide_x", "base_slide_y", "base_hinge_z")]
    base_err = float(np.hypot(pose[0] - W.BASE_PREGRASP[0], pose[1] - W.BASE_PREGRASP[1]))
    xy_res = float(np.linalg.norm(site[:2] - cup[:2]))
    z_err = abs(site[2] - W.REACH_SITE_OFFSET[2])

    checks = {
        "zero_contact": first_contact_t is None,
        "cup_shift_mm": round(cup_max_shift * 1000, 2),
        "base_err_mm": round(base_err * 1000, 2),
        "end_xy_residual_mm": round(xy_res * 1000, 2),
        "end_z_off_mm": round(z_err * 1000, 2),
        "first_contact_t": first_contact_t,
    }
    ok = (checks["zero_contact"]
          and checks["cup_shift_mm"] < CUP_SHIFT_TOL_MM
          and checks["base_err_mm"] <= W.BASE_TOL_XY * 1000
          and checks["end_xy_residual_mm"] <= 20
          and z_err <= W.REACH_SITE_TOL)
    result = {
        "method": "执行器干跑：真实 JointWaypointExecutor + 伺服动力学（R1 口径）",
        "checks": checks,
        "end_site": [round(float(v), 4) for v in site],
        "timeline": timeline,
        "pass": ok,
    }
    out_dir = PROJECT_ROOT / "evidence" / "selftest"
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "dry_run.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"[dryrun] 零接触: {checks['zero_contact']}（首触 t={first_contact_t}）")
    print(f"[dryrun] 杯位移 {checks['cup_shift_mm']}mm (<{CUP_SHIFT_TOL_MM}) | "
          f"底座漂移 {checks['base_err_mm']}mm (<= {W.BASE_TOL_XY * 1000:.0f})")
    print(f"[dryrun] 终点 site={result['end_site']} xy 残差 {checks['end_xy_residual_mm']}mm "
          f"z 偏 {checks['end_z_off_mm']}mm (<= {W.REACH_SITE_TOL * 1000:.0f})")
    print(f"[dryrun] 结果: {'PASS' if ok else 'FAIL'}（明细 {out_dir / 'dry_run.json'}）")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
