#!/usr/bin/env python3
"""打印杯子包围盒与夹爪行程对比，核定可抓性（方案 T3 前置实测 / H4、R3）。

用法：python3 scripts/print_object_bbox.py [--xml models/home_scene.xml]
输出：mug_5/mug_6 的 body 质量、世界包围盒、杯底/杯口偏移、
      右夹爪开口行程与建议闭合目标公式。
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

from r1pro_demo.render import import_mujoco_with_fallback  # noqa: E402

mujoco = import_mujoco_with_fallback()  # noqa: E402

from r1pro_demo.build_model import build, NamedModel, MUG5_BODY, MUG6_BODY  # noqa: E402


def body_subtree_ids(model, bid: int) -> list[int]:
    """bid 及其全部子孙 body（杯体几何在子 body object_mug_5 上）。"""
    ids = [bid]
    frontier = [bid]
    while frontier:
        parent = frontier.pop()
        for child in range(model.nbody):
            if model.body_parentid[child] == parent and child != parent:
                ids.append(child)
                frontier.append(child)
    return ids


def body_aabb_world(model, data, body_name: str):
    """body 子树下全部 geom 的世界 aabb 并集（保守：对 half 取 |R| 变换）。"""
    bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body_name)
    if bid < 0:
        raise ValueError(f"body not found: {body_name}")
    subtree = set(body_subtree_ids(model, bid))
    lo = np_full(3, 1e9)
    hi = np_full(3, -1e9)
    n_used = 0
    for g in range(model.ngeom):
        if model.geom_bodyid[g] not in subtree:
            continue
        n_used += 1
        center_local = model.geom_aabb[g, :3]
        half_local = model.geom_aabb[g, 3:]
        R = data.geom_xmat[g].reshape(3, 3)
        # geom_aabb center 相对 body frame：扣除 geom 局部 pos（cylinder 等解析体实测口径）
        center = data.geom_xpos[g] + R @ (center_local - model.geom_pos[g])
        half = np.abs(R) @ half_local  # 保守包围
        lo = np.minimum(lo, center - half)
        hi = np.maximum(hi, center + half)
    if n_used == 0:
        raise ValueError(f"no geoms under body subtree: {body_name}")
    return lo, hi


def np_full(n, v):
    return np.full(n, float(v))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--xml", default=str(PROJECT_ROOT / "models" / "home_scene.xml"))
    args = parser.parse_args()

    model = build(args.xml)
    named = NamedModel(model)
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)

    print("[bbox] === 杯子实测（home 位姿，世界系） ===")
    info = {}
    for mug in (MUG5_BODY, MUG6_BODY):
        bid = named.body_id(mug)
        lo, hi = body_aabb_world(model, data, mug)
        size = hi - lo
        mass = float(model.body_subtreemass[bid])  # 含子 body（凸分解碰撞网格在外层）
        # body frame 原点相对包围盒
        bpos = data.xpos[bid]
        info[mug] = {
            "size": size.tolist(), "lo": lo.tolist(), "hi": hi.tolist(),
            "mass_kg": mass, "body_pos": bpos.tolist(),
            "bottom_offset": float(bpos[2] - lo[2]),
        }
        print(f"  {mug}:")
        print(f"    body_pos      = [{bpos[0]:+.4f} {bpos[1]:+.4f} {bpos[2]:+.4f}]")
        print(f"    aabb size     = [{size[0]:.4f} {size[1]:.4f} {size[2]:.4f}] (m)")
        print(f"    aabb lo       = [{lo[0]:+.4f} {lo[1]:+.4f} {lo[2]:+.4f}]")
        print(f"    aabb hi       = [{hi[0]:+.4f} {hi[1]:+.4f} {hi[2]:+.4f}]")
        print(f"    bottom_offset = {bpos[2] - lo[2]:+.4f} (body 原点高出杯底)")
        print(f"    body_mass     = {mass * 1000:.1f} g")

    # 竖直状态下的杯身水平外径（不含把手方向的可能外扩，取 x/y 各向）
    m5 = info[MUG5_BODY]
    dia_x, dia_y = m5["size"][0], m5["size"][1]
    print("[bbox] === 夹爪行程对比 ===")
    print("  右夹爪：2 × prismatic 指，各 0 ~ 0.05 m；开口宽度 ≈ q1 + q2 - 0.0031（上游注明零位重叠 3.1 mm）")
    print(f"  mug_5 水平外径：x 向 {dia_x * 1000:.1f} mm，y 向 {dia_y * 1000:.1f} mm")
    for label, dia in (("x 向", dia_x), ("y 向", dia_y)):
        target = dia + 0.0031 - 0.004  # 目标开口 = 杯径 + 0.0031 - 每指 2mm 余量 ×2
        q_each = target / 2.0
        feasible = q_each <= 0.05
        print(f"    以 {label} 夹持：目标开口 {target * 1000:.1f} mm -> 每指目标 {q_each * 1000:.1f} mm"
              f" [{'可抓' if feasible else '超出行程，需走 R3 降级（缩放杯体）'}]")
    print("[bbox] 提示：若两向均不可抓，按 R3 顺序降级：mug_5 -> mug_6 -> scale 0.12->0.10 -> 自制圆柱杯")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
