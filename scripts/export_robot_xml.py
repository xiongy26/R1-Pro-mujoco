#!/usr/bin/env python3
"""一次性工具：官方 URDF -> MjSpec 手术 -> 导出机器人 MJCF（方案 4.1 默认路径）。

手术内容（对应架构方案 4.1 关键设计决策）：
  (a) 给 URDF 根 body（base_link）挂平面底座链：base_slide_x -> base_slide_y ->
      base_hinge_z 三个关节（先平移后旋转，保证轴始终为世界系轴向）；
      轮子/转向连杆在 URDF 中本就是 fixed link，仅将其碰撞 geom 关闭，保持纯视觉。
  (b) 追加 3 个底座位置伺服执行器（低增益）。
  (c) 写入 home 关键帧（上游 HOME_QPOS_BY_JOINT + 底座原点）。
  (d) 右夹爪两指之间加 grasp_site，供抓取关键帧示教与验证取数。
  (e) 全部 URDF body 设 gravcomp=1（沿用上游重力补偿调参；杯子等场景物体不受影响，
      因为它们不在本 XML 内）。

产物 assets/r1_pro/r1_pro_robot.xml 为 <mujocoinclude> 根的片段，由 models/ 下
的主 XML 统一 include（compiler/meshdir/option 等顶层设置由主 XML 提供）。
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco

PROJECT_ROOT = Path(__file__).resolve().parent.parent
URDF_PATH = PROJECT_ROOT / "assets" / "r1_pro" / "robot.urdf"
OUT_PATH = PROJECT_ROOT / "assets" / "r1_pro" / "r1_pro_robot.xml"
UPSTREAM_COMMIT = "8b708f31f299eeb90404db1497b30ce44f7b8544"  # galaxea_r1pro4mujoco

TIMESTEP = 0.002

# 上游 galaxea_r1pro4mujoco model.py 的命名 home pose（弧度 / 米）
HOME_QPOS_BY_JOINT = {
    "torso_joint1": 0.7,
    "torso_joint2": -1.4,
    "torso_joint3": -0.9,
    "torso_joint4": 0.0,
    "left_arm_joint1": -0.4,
    "left_arm_joint2": 1.3,
    "left_arm_joint3": -0.7,
    "left_arm_joint4": -1.57,
    "left_arm_joint5": 1.3,
    "left_arm_joint6": -0.4,
    "left_arm_joint7": -0.8,
    "left_gripper_finger_joint1": 0.02,
    "left_gripper_finger_joint2": 0.02,
    "right_arm_joint1": -0.4,
    "right_arm_joint2": -1.3,
    "right_arm_joint3": 0.7,
    "right_arm_joint4": -1.57,
    "right_arm_joint5": -1.3,
    "right_arm_joint6": -0.4,
    "right_arm_joint7": 0.8,
    "right_gripper_finger_joint1": 0.02,
    "right_gripper_finger_joint2": 0.02,
}

# 上游按有效惯量分组的 PD 位置伺服参数（kp, kv, damping, armature）
_TORSO = (
    (1000.0, 220.0, 2.0, 0.05),
    (800.0, 140.0, 2.0, 0.05),
    (600.0, 90.0, 1.0, 0.05),
    (400.0, 60.0, 1.0, 0.05),
)
_ARM = (
    (800.0, 24.0, 0.50, 0.020),
    (800.0, 30.0, 0.50, 0.020),
    (500.0, 14.0, 0.25, 0.010),
    (500.0, 14.0, 0.25, 0.010),
    (180.0, 3.0, 0.05, 0.005),
    (180.0, 3.0, 0.05, 0.005),
    (150.0, 3.0, 0.05, 0.005),
)
_GRIPPER = (1000.0, 10.0, 1.0, 0.002)

# 底座平面执行器（低增益位置伺服，具体数值随 R4 调参口径演进）
# (name, joint, kp, kv, forcerange, ctrlrange, damping)；ctrlrange 允许负坐标
# （BASE_NAV/BASE_PREGRASP 的 y=-0.03）。
# Q2：kp 400->600 / kv 80->120——REACH 减速段臂摆反作用曾把底座物理推离
# 命令位姿 5.7cm，提高等效刚度配合 REACH 的世界系位姿门。
BASE_ACTUATORS = [
    ("act_base_slide_x", "base_slide_x", 600.0, 120.0, 400.0, (-5.0, 5.0), 20.0),
    ("act_base_slide_y", "base_slide_y", 600.0, 120.0, 400.0, (-5.0, 5.0), 20.0),
    ("act_base_hinge_z", "base_hinge_z", 200.0, 40.0, 200.0, (-3.2, 3.2), 10.0),
]

BASE_JOINT_NAMES = ["base_slide_x", "base_slide_y", "base_hinge_z"]


def _servo_parameters(joint_name: str) -> tuple[float, float, float, float]:
    if joint_name.startswith("torso_joint"):
        return _TORSO[int(joint_name.removeprefix("torso_joint")) - 1]
    if "_arm_joint" in joint_name:
        return _ARM[int(joint_name.rsplit("joint", 1)[1]) - 1]
    if "_gripper_finger_joint" in joint_name:
        return _GRIPPER
    raise KeyError(f"No servo parameters for joint {joint_name!r}")


def _load_urdf_limits() -> dict[str, tuple[float, float, float]]:
    """从 URDF 读取 (lower, upper, effort)，与上游 model.py 相同的口径。"""
    root = ET.parse(URDF_PATH).getroot()
    limits: dict[str, tuple[float, float, float]] = {}
    for joint in root.findall("joint"):
        if joint.get("type") == "fixed":
            continue
        limit = joint.find("limit")
        if limit is None:
            raise ValueError(f"Active joint {joint.get('name')} has no URDF limits")
        limits[joint.get("name", "")] = (
            float(limit.get("lower", "-inf")),
            float(limit.get("upper", "inf")),
            float(limit.get("effort", "inf")),
        )
    return limits


def _root_body(spec: mujoco.MjSpec) -> mujoco.MjsBody:
    """URDF 根 body（worldbody 的直接子 body，名为 base_link）。"""
    for body in spec.bodies:
        if body.name == "base_link":
            return body
    raise ValueError("URDF root body 'base_link' not found in spec")


def _add_planar_base(spec: mujoco.MjSpec, root: mujoco.MjsBody) -> None:
    """手术 (a)：根 body 挂 3 关节平面底座；轮子/转向碰撞 geom 改纯视觉。

    一个 body 可复合多个关节（MuJoCo 按声明顺序复合），故无需 reparent。
    3 个关节恰构成世界系 x 平移 -> y 平移 -> z 偏航，符合方案 6.2 的平面 3 DOF。
    """
    # 底座抬高量：使底盘碰撞体/视觉轮略高于地面（无 z 自由度，高度固定，
    # 由主场景按此值取相对世界原点的悬浮高度）。
    BASE_CLEARANCE_Z = 0.02
    root.pos[2] = BASE_CLEARANCE_Z

    root.add_joint(name="base_slide_x", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[1, 0, 0])
    root.add_joint(name="base_slide_y", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[0, 1, 0])
    root.add_joint(name="base_hinge_z", type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 0, 1])

    # 轮子/转向连杆仅作视觉（关碰撞、保留渲染）；底盘本体碰撞保留防穿桌
    n_visualized = 0
    for body in spec.bodies:
        if "wheel" in body.name or "steer" in body.name:
            for geom in body.geoms:
                geom.contype = 0
                geom.conaffinity = 0
                n_visualized += 1
    print(f"[export] wheel/steer collision geoms disabled: {n_visualized}")


def _add_grasp_site(spec: mujoco.MjSpec) -> None:
    """手术 (d)：右夹爪两指对称中心加 grasp_site。

    编译时无关节的夹爪 body 可能被并入腕部（审查实测），故优先
    right_gripper_link，缺失时退到 right_arm_link7；site 随融合保留。
    """
    target = next((b for b in spec.bodies if b.name == "right_gripper_link"), None)
    if target is None:
        target = next(b for b in spec.bodies if b.name == "right_arm_link7")
    # 指关节位于 gripper link 原点下方 z=-0.0369（见 URDF finger joint origin）
    target.add_site(name="grasp_site", pos=[0.0, 0.0, -0.0369], size=[0.005, 0.005, 0.005])


def _add_actuators(spec: mujoco.MjSpec, limits: dict) -> None:
    """手术 (b)：22 个关节伺服（上游参数）+ 3 个底座低增益伺服。"""
    for joint in spec.joints:
        if joint.name in BASE_JOINT_NAMES:
            continue
        lower, upper, effort = limits[joint.name]
        kp, kv, damping, armature = _servo_parameters(joint.name)
        joint.damping[:] = damping
        joint.armature = armature
        actuator = spec.add_actuator(
            name=f"act_{joint.name}",
            trntype=mujoco.mjtTrn.mjTRN_JOINT,
            target=joint.name,
        )
        actuator.set_to_position(kp=kp, kv=kv)
        actuator.ctrllimited = 1
        actuator.ctrlrange[:] = [lower, upper]
        actuator.forcelimited = 1
        actuator.forcerange[:] = [-effort, effort]

    for name, joint, kp, kv, force, ctrl_range, damping in BASE_ACTUATORS:
        base_joint = next(j for j in spec.joints if j.name == joint)
        base_joint.damping[:] = damping
        actuator = spec.add_actuator(
            name=name, trntype=mujoco.mjtTrn.mjTRN_JOINT, target=joint
        )
        actuator.set_to_position(kp=kp, kv=kv)
        actuator.ctrllimited = 1
        actuator.ctrlrange[:] = list(ctrl_range)
        actuator.forcelimited = 1
        actuator.forcerange[:] = [-force, force]


def main() -> int:
    limits = _load_urdf_limits()
    spec = mujoco.MjSpec.from_file(str(URDF_PATH))
    # URDF 默认 fusestatic=True。当前编译后再 to_xml 的流程会丢失
    # 固定连杆的累计变换；保留原始层级，确保轮子、肩座、相机和夹爪对齐。
    spec.compiler.fusestatic = False

    spec.modelname = "galaxea_r1_pro"
    spec.option.timestep = TIMESTEP
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.solver = mujoco.mjtSolver.mjSOL_NEWTON
    spec.option.gravity[:] = [0.0, 0.0, -9.81]
    spec.option.iterations = 50
    spec.option.ls_iterations = 10

    # 沿用上游：机器人 body 全部重力补偿（场景物体不在此 spec 内，不受影响）
    for body in spec.bodies:
        body.gravcomp = 1.0

    root = _root_body(spec)
    _add_planar_base(spec, root)
    _add_grasp_site(spec)
    _add_actuators(spec, limits)

    # 导出 MJCF（不写 keyframe：home 关键帧由主 XML 统一定义，避免与场景
    # 完整 qpos（含杯子 freejoint）重名/维度冲突）
    model = spec.compile()

    # 导出 MJCF，并整理为可被主 XML include 的片段：
    #  - 根元素 <mujoco> -> <mujocoinclude>
    #  - 剥掉 option/compiler/visual 等顶层设置（由主 XML 统一提供，避免 include 冲突）
    #  - mesh file 统一加 r1_pro/ 前缀（主 XML 的 meshdir=../assets）
    xml_text = spec.to_xml()
    tree = ET.ElementTree(ET.fromstring(xml_text))
    dom_root = tree.getroot()
    dom_root.tag = "mujocoinclude"
    for tag in ("option", "compiler", "visual", "statistic", "default", "size"):
        for elem in dom_root.findall(tag):
            dom_root.remove(elem)
    for mesh in dom_root.iter("mesh"):
        file_attr = mesh.get("file", "")
        if file_attr.startswith("meshes/"):
            mesh.set("file", f"r1_pro/{file_attr}")
    xml_str = ET.tostring(dom_root, encoding="unicode")
    OUT_PATH.write_text(
        xml_str
        + f"\n<!-- 来源: FrankYanhanSun/galaxea_r1pro4mujoco @{UPSTREAM_COMMIT} (Apache-2.0) -->\n",
        encoding="utf-8",
    )

    # 摘要输出
    print(f"[export] written: {OUT_PATH}")
    print(f"[export] nq={model.nq} nv={model.nv} nu={model.nu} nkey={model.nkey}")
    joints = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, i) for i in range(model.njnt)]
    actuators = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i) for i in range(model.nu)]
    print("[export] joints:", joints)
    print("[export] actuators:", actuators)
    assert model.nq == model.nv, "nq must equal nv"
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
