#!/usr/bin/env python3
"""A4/A5 复核（独立于状态机逻辑）：读 run_log.jsonl 与 result.json 复算物理判据。

用法：python3 scripts/check_evidence.py evidence/result.json
退出码：全判据通过且 success==true -> 0，否则 1。
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

TABLETOP_Z = 0.75
POS_ERR_TOL = 0.05
REST_Z_TOL = 0.02
UPRIGHT_TOL_DEG = 30.0
REST_VEL = 0.01
REQUIRED_STATES = ["INIT", "NAVIGATE", "ALIGN", "REACH", "GRASP",
                   "LIFT", "TRANSPORT", "PLACE", "RETREAT", "DONE"]


def upright_deg_from_quat(quat) -> float:
    """由四元数旋转 z 轴，取与竖直的夹角。"""
    w, x, y, z = quat
    # R[2][2] = 1 - 2(x^2 + y^2)
    zz = 1.0 - 2.0 * (x * x + y * y)
    return math.degrees(math.acos(max(-1.0, min(1.0, zz))))


def main() -> int:
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    result_path = Path(sys.argv[1])
    result = json.loads(result_path.read_text(encoding="utf-8"))
    log_path = result_path.parent / "run_log.jsonl"
    ticks = []
    with open(log_path, encoding="utf-8") as f:
        for line in f:
            rec = json.loads(line)
            if rec.get("event") == "tick" and "mug5_vel" in rec:
                ticks.append(rec)

    problems: list[str] = []

    # --- result.json 契约层 ---
    if result.get("success") is not True:
        problems.append(f"success != true (failed_state={result.get('failed_state')}, "
                        f"reason={result.get('failure_reason')})")
    timeline_states = [s["state"] for s in result.get("stage_timeline", [])]
    for st in REQUIRED_STATES:
        if st not in timeline_states:
            problems.append(f"stage_timeline 缺少状态 {st}")

    # --- A5 物理复算（用 run_log 末段独立复算，防状态机自身逻辑错误） ---
    if len(ticks) < 12:
        problems.append(f"tick 样本不足（{len(ticks)} 条），无法复算")
    else:
        tail = ticks[-10:]
        # 速度：末段 tick 全部静止
        vels = [math.sqrt(sum(v * v for v in t["mug5_vel"][:3])) for t in tail]
        vel_ok = all(v < REST_VEL for v in vels)
        if not vel_ok:
            problems.append(f"复算 vel_ok=false（末段最大 |v|={max(vels):.5f} m/s）")

        last = ticks[-1]
        mug5 = last["mug5"]
        target = result["target_pos"]
        pos_err = math.hypot(mug5[0] - target[0], mug5[1] - target[1])
        if pos_err > POS_ERR_TOL:
            problems.append(f"复算 pos_err={pos_err * 100:.2f}cm > 5cm")

        bottom_z = last.get("mug5_bottom_z")
        if bottom_z is None:
            print("[check] === FAIL：tick 缺 mug5_bottom_z 字段 ===")
            return 1
        rest_z_err = abs(bottom_z - TABLETOP_Z)
        if rest_z_err > REST_Z_TOL:
            problems.append(f"复算 rest_z_err={rest_z_err * 100:.2f}cm > 2cm")

        upright = upright_deg_from_quat(last["mug5_quat"])
        if upright > UPRIGHT_TOL_DEG:
            problems.append(f"复算 upright={upright:.1f}° > 30°")

        checks = result.get("checks", {})
        if abs(checks.get("pos_err_m", 9) - pos_err) > 0.01:
            problems.append("result.checks.pos_err_m 与日志复算不一致")
        if checks.get("vel_ok") is not True:
            problems.append("checks.vel_ok != true")
        if checks.get("gripper_released") is not True:
            problems.append("checks.gripper_released != true")
        if checks.get("grasp_contact_ok") is not True:
            problems.append("checks.grasp_contact_ok != true")
        if checks.get("no_model_error") is not True:
            problems.append("checks.no_model_error != true")

        print("[check] === 物理判据复算（run_log 末段独立计算） ===")
        print(f"  pos_err      = {pos_err * 100:.2f} cm (tol 5)")
        print(f"  rest_z_err   = {abs(bottom_z - TABLETOP_Z) * 100:.2f} cm (tol 2)")
        print(f"  末段 |v| max = {max(vels):.5f} m/s (tol {REST_VEL})")
        print(f"  upright      = {upright:.1f}° (tol 30)")
        print(f"  tick 样本    = {len(ticks)} 条")

    if problems:
        print("[check] === FAIL ===")
        for i, p in enumerate(problems, 1):
            print(f"  [{i}] {p}")
        return 1
    print("[check] === PASS：A4/A5 全判据复算通过 ===")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
