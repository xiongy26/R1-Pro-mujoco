#!/usr/bin/env python3
"""资产校验（T1 验收 / A2）：加载模型、打印 DOF 清单、断言关节数量、渲染非全黑帧。

用法：
  python3 scripts/verify_assets.py            # 机器人级（models/robot_only.xml）
  python3 scripts/verify_assets.py --scene    # 场景级（models/home_scene.xml，T2）
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

from r1pro_demo.render import import_mujoco_with_fallback, is_blank, render_frame  # noqa: E402

mujoco = import_mujoco_with_fallback()  # noqa: E402  (GL 后端阶梯后再导入)

from r1pro_demo.build_model import NamedModel  # noqa: E402

# 关节数量断言口径（方案 T1 判据 2）
EXPECTED_ARM = 14      # left/right 各 7
EXPECTED_TORSO = 4
MIN_GRIPPER = 2        # 实测 4（每指 1 个 prismatic 关节 × 2 指 × 双手）
EXPECTED_BASE = 3      # 平面 3 DOF


def _count_and_check(named: NamedModel, check_base: bool, args_scene: bool = False) -> bool:
    model = named.model
    ok = True
    joints = named.joint_names()

    def count(prefix: str) -> list[str]:
        # P2：场景含无名 freejoint，mj_id2name 返回 None，必须过滤
        return [j for j in joints if j is not None and j.startswith(prefix)]

    left_arm = count("left_arm_joint")
    right_arm = count("right_arm_joint")
    torso = count("torso_joint")
    gripper = count("left_gripper_finger_joint") + count("right_gripper_finger_joint")
    base = [j for j in ("base_slide_x", "base_slide_y", "base_hinge_z") if j in joints]

    def report(label: str, names: list[str], expect_min: int, expect_exact: int | None = None):
        nonlocal ok
        good = len(names) >= expect_min and (expect_exact is None or len(names) == expect_exact)
        ok = ok and good
        print(f"  {label}: {len(names)} (期望 >= {expect_min}"
              + (f", == {expect_exact}" if expect_exact is not None else "") + ")"
              + ("" if good else "  <-- FAIL"))

    print("[verify] 关节分组：")
    report("躯干 torso_joint1-4", torso, EXPECTED_TORSO, EXPECTED_TORSO)
    report("左臂 left_arm_joint1-7", left_arm, 7, 7)
    report("右臂 right_arm_joint1-7", right_arm, 7, 7)
    report("臂小计", left_arm + right_arm, EXPECTED_ARM, EXPECTED_ARM)
    report("夹爪指关节", gripper, MIN_GRIPPER)
    if check_base:
        report("底座平面关节", base, EXPECTED_BASE, EXPECTED_BASE)

    print(f"[verify] nq={model.nq} nv={model.nv} nu={model.nu}")
    if args_scene:
        # 场景含 2 个杯子 freejoint（各 7 qpos / 6 dof）：nq=39 / nv=37，nq!=nv 属物理正确
        # （P3：跳过通用 nq==nv 断言）
        if model.nu != 25:
            print(f"  期望 nu=25（22 关节伺服 + 3 底座），实际 {model.nu}  <-- FAIL")
            ok = False
        if (model.nq, model.nv) != (39, 37):
            print(f"  期望场景 nq=39 / nv=37（2 freejoint + 25 机器人 DOF），"
                  f"实际 nq={model.nq} / nv={model.nv}  <-- FAIL")
            ok = False
    else:
        if model.nq != model.nv:
            print("  nq != nv  <-- FAIL")
            ok = False
        if model.nu != 25:
            print(f"  期望 nu=25（22 关节伺服 + 3 底座），实际 {model.nu}  <-- FAIL")
            ok = False
        if (model.nq, model.nv) != (25, 25):
            print(f"  期望机器人 nq=nv=25，实际 nq={model.nq} / nv={model.nv}  <-- FAIL")
            ok = False
    return ok


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", action="store_true", help="校验完整家庭场景而非单机器人")
    parser.add_argument("--out", default=None, help="证据输出目录（默认 evidence/）")
    args = parser.parse_args()
    out_dir = Path(args.out) if args.out else PROJECT_ROOT / "evidence"

    if args.scene:
        xml_path = PROJECT_ROOT / "models" / "home_scene.xml"
        cams = [("cam_top", "scene_top.png"), ("cam_front", "scene_front.png")]
    else:
        xml_path = PROJECT_ROOT / "models" / "robot_only.xml"
        cams = [("cam_closeup", "robot_closeup.png")]

    print(f"[verify] 加载 {xml_path}")
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    named = NamedModel(model)
    ok = _count_and_check(named, check_base=True, args_scene=args.scene)

    print("[verify] 关节名清单：")
    for i, name in enumerate(named.joint_names()):
        adr = model.jnt_qposadr[i]
        lo, hi = model.jnt_range[i]
        rng = f"[{lo:+.3f}, {hi:+.3f}]" if model.jnt_limited[i] else "(unlimited)"
        print(f"  [{adr:2d}] {name}  {rng}")
    print("[verify] 执行器名清单：")
    for name in named.actuator_names():
        print(f"  {name}")

    data = mujoco.MjData(model)
    if model.nkey > 0:
        mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)

    # 渲染非全黑校验
    out_dir.mkdir(parents=True, exist_ok=True)
    for cam_name, fname in cams:
        if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, cam_name) < 0:
            print(f"[verify] 相机 {cam_name} 不存在，跳过渲染（FAIL）")
            ok = False
            continue
        pixels = render_frame(model, data, cam_name, out_dir / fname)
        blank = is_blank(pixels)
        print(f"[verify] 渲染 {fname}: std={pixels.std():.1f} {'<-- BLANK!' if blank else 'ok'}")
        ok = ok and not blank

    if args.scene:
        # 场景元素计数（A3 佐证）：地板/餐桌/沙发/柜/灯/双杯
        geom_ok = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "floor") >= 0
        print(f"[verify] 场景元素 floor(geom): {'ok' if geom_ok else '<-- MISSING'}")
        ok = ok and geom_ok
        for name in ("front_object_table", "body_obj_mug_5", "body_obj_mug_6",
                     "sofa_base", "cabinet_body", "lamp_body"):
            found = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name) >= 0
            print(f"[verify] 场景元素 {name}: {'ok' if found else '<-- MISSING'}")
            ok = ok and found
        # 关键命名契约
        for name in ("cam_top", "cam_front", "cam_side", "target_place_site", "grasp_site"):
            found = (
                mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, name) >= 0
                or mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, name) >= 0
            )
            print(f"[verify] 契约名 {name}: {'ok' if found else '<-- MISSING'}")
            ok = ok and found

    print(f"[verify] 结果: {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
