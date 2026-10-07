#!/usr/bin/env python3
"""位姿探针（T3 示教辅助，R8）：对候选右臂关节角批量输出末端位姿。

用法：
  python3 scripts/pose_probe.py --probes scripts/probes.json [--out evidence/probe_out.json]

每个 probe 指定若干关节角的覆盖值（其余关节保持 home），输出：
  grasp_site 世界坐标、夹爪开合方向（gripper y 轴）、指尖方向（-z 轴）、
  与杯身中部目标点的距离。供 waypoints 示教收敛使用。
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

# 杯身中部目标（抓取时 grasp_site 应到达的位置附近；随 bbox 实测微调）
GRASP_TARGET = np.array([1.62, 0.05, 0.80])

RIGHT_ARM = [f"right_arm_joint{i}" for i in range(1, 8)]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--xml", default=str(PROJECT_ROOT / "models" / "home_scene.xml"))
    parser.add_argument("--probes", default=str(PROJECT_ROOT / "scripts" / "probes.json"))
    parser.add_argument("--out", default=str(PROJECT_ROOT / "evidence" / "selftest" / "probe_out.json"),
                        help="输出路径（Q4：默认 selftest 目录，不混官方取证）")
    parser.add_argument("--target", nargs=3, type=float, default=None,
                        help="覆盖抓取目标点 x y z")
    args = parser.parse_args()
    target = np.array(args.target) if args.target else GRASP_TARGET

    model = build(args.xml)
    named = NamedModel(model)
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)

    probes = json.loads(Path(args.probes).read_text(encoding="utf-8"))["probes"]
    results = []
    print(f"[probe] 抓取目标点 = [{target[0]:+.3f} {target[1]:+.3f} {target[2]:+.3f}]")
    print(f"[probe] {'name':8s} {'grasp_site':34s} {'dist_m':>7s} {'指尖方向':22s} {'开合方向':22s}")
    for probe in probes:
        mujoco.mj_resetDataKeyframe(model, data, 0)
        for jname, value in probe.get("joints", {}).items():
            data.qpos[named.joint_qpos_adr(jname)] = float(value)
        mujoco.mj_forward(model, data)
        sid = named.site_id("grasp_site")
        spos = data.site_xpos[sid].copy()
        xmat = data.site_xmat[sid].reshape(3, 3)  # site 旋转 = 所在连杆旋转
        tip_dir = -xmat[:, 2]   # gripper -z：指尖指向
        jaw_dir = xmat[:, 1]    # gripper +y：指开合方向（两指沿 ±y）
        dist = float(np.linalg.norm(spos - target))
        results.append({
            "name": probe["name"],
            "joints": probe.get("joints", {}),
            "grasp_site": spos.tolist(),
            "tip_dir": tip_dir.tolist(),
            "jaw_dir": jaw_dir.tolist(),
            "dist_to_target_m": dist,
        })
        fmt = lambda v: f"[{v[0]:+.3f} {v[1]:+.3f} {v[2]:+.3f}]"  # noqa: E731
        print(f"[probe] {probe['name']:8s} {fmt(spos):34s} {dist:7.3f} {fmt(tip_dir):22s} {fmt(jaw_dir):22s}")

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps({"target": target.tolist(), "results": results},
                              ensure_ascii=False, indent=1), encoding="utf-8")
    best = min(results, key=lambda r: r["dist_to_target_m"])
    print(f"[probe] 最接近目标: {best['name']} dist={best['dist_to_target_m']:.3f} m")
    print(f"[probe] 明细已写 {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
