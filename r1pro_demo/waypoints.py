"""示教关键帧与底座位姿（方案 5.1 契约）。

数值来源与校准方式（修复轮 1，2026-10-07）：
  - HOME_JOINTS 来自上游 galaxea_r1pro4mujoco 的 HOME_QPOS_BY_JOINT（双臂收拢）。
  - 右臂关键帧基于审查探针实测（evidence/review/probe_out.json）解析重示教：
    探针表明 home 躯干下右臂 grasp_site 在底座系 (0.31,-0.40,0.77)（方位 -52°），
    torso_joint4 绕 z 转 +56.7° 把臂带向正前方且使 jaw 开合方向对准世界 ±x
    （避开 +y 侧把手）；j1 前摆 +17°、j4 伸肘 +20° 把水平距离从 0.51 m 伸至约
    0.7 m。残余误差由 GRASP/PLACE 入口的底座闭环补偿吸收（site 与底座刚体固连）。
  - mug_5 已按 R3 降级缩放 0.12 -> 0.11（杯身碰撞宽 89.1 mm < 爪最大开口 96.9 mm）。
"""

from __future__ import annotations

# ---- 场景几何常量（与 models/home_scene.xml 保持一致，scene_layout 锁定口径） ----
TABLETOP_Z = 0.75                 # 桌面顶高度
MUG5_START_XY = (1.62, 0.05)      # mug_5 初始位置（XML body pos 同步）
TARGET_XY = (1.62, 0.33)          # 目标放置点（target_place_site）

# ---- home（上游命名 home pose，双臂收拢、夹爪微开 20mm） ----
HOME_JOINTS: dict[str, float] = {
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

# ---- 底座位姿 (x, y, yaw)；起点为原点、面朝 +x ----
# 审查 r2 实测底座安全边界：y=0.01 时 base_x<=1.30 无接触（1.35 起穿桌）。
# BASE_PREGRASP=(1.15,0.01,0) 下 FK 预期 site 世界 (1.677,0.033,0.782)（审查 FK 扫描），
# 距杯心 6.0cm，由 GRASP 入口的底座闭环补偿吸收（trim 后残差门 2cm，见 BASE_TRIM_RES_TOL）。
BASE_START: tuple[float, float, float] = (0.0, 0.0, 0.0)
BASE_NAV = (1.00, 0.01, 0.0)         # NAVIGATE 终点（pregrasp 后方 15cm）
BASE_PREGRASP: tuple[float, float, float] = (1.15, 0.01, 0.0)
BASE_PLACE: tuple[float, float, float] = (1.15, 0.29, 0.0)   # 横移 0.28m 搬运
BASE_RETREAT = (0.85, 0.29, 0.0)     # RETREAT：PLACE 后方 0.3m

# Q2/R5：底座 hold 前馈补偿。位置伺服无前馈，臂横向反力（约 15N 持续）使底座
# 稳态漂移 ≈ F/kp600 ≈ 25mm（r5 干跑实测 24.5-29.6mm，-y 向）。hold 目标 y
# 前馈 +25mm 抵消，使物理位姿回到名义附近（门判据不变，仍对名义 BASE_PREGRASP）。
BASE_HOLD_Y_FEEDFORWARD = 0.025

# REACH 完成门的 site 底座系 FK 预期偏移（r4 交付臂型 j1=-0.30/j4=-1.42/j7=0.65 实测；
# 世界落点 (1.630,0.051,0.788)，xy 残差 10mm -> 下探指垫-杯壁间隙 13.4mm >= 8mm）
REACH_SITE_OFFSET = (0.480, 0.041, 0.788)
REACH_SITE_TOL = 0.03
SWING_MIN_Z = 0.93           # Q1：swing 悬停点最低高度（物理沉降口径；预留插值中段下垂）
SWING_XY_TOL = 0.02          # swing 悬停点 xy 残差门（对杯心动态位置）

# ---- 右臂示教关键帧（含躯干；按物理沉降标定收敛，数值以常量为准） ----
# 出口 site 底座系 (0.480,0.045,0.801)，xy 残差 1.1cm——指垫不再横扫杯壁；
# 该臂型指尖上翘更明显（tip_z=+0.24），闭合动作即竖直向下的夹持，trim 仅微调。
ARM_PREGRASP: dict[str, float] = {
    "torso_joint1": 0.7,
    "torso_joint2": -1.4,
    "torso_joint3": -0.9,
    "torso_joint4": 0.99,
    "right_arm_joint1": -0.30,
    "right_arm_joint2": -1.10,
    "right_arm_joint3": 0.3,
    "right_arm_joint4": -1.38,
    "right_arm_joint5": -0.9,
    # R3 方法论：j6/j7 为沉降标定补偿值（抵消位置伺服重力下垂），
    # 抵消位置伺服重力下垂，不再复用 home 值。
    "right_arm_joint6": -0.50,
    # Q1/S3：j7 不再复用 home 的 0.8——显式避让偏置 0.65（腕滚 8.6°，爪座离开 +y 把手侧）。
    # 经物理沉降复验（见 evidence/selftest/ 标定与干跑输出）。
    "right_arm_joint7": 0.65,
}
# Q1/R2：REACH 三段式接近的横移端点。ARM_SWING 为物理沉降标定值（物理悬停
# (1.6106,-0.0294,0.9651)：零接触、杯移 0、z 0.965 预留插值中段下垂；y 偏
# -2.9cm 为深抬档中最小，压 descend 的 y 行程）；补偿量 j7=0.25/j6=-0.70
# 抵消位置伺服重力下垂（r5 实测）。
# 原地抬臂段（home -> 高位收拢）：j1/torso 不动，site 保持在远端 (0.27,-0.38)
# 上方抬升，远离杯 (0.47,0.04) 30cm+，横移前的零风险段；j7/j6 补偿在远端完成。
ARM_LIFT_PREP: dict[str, float] = {
    "right_arm_joint2": -1.65,
    "right_arm_joint4": -1.72,
    "right_arm_joint6": -0.70,
    "right_arm_joint7": 0.25,
}
ARM_SWING: dict[str, float] = {
    "torso_joint4": 0.99,
    "right_arm_joint1": -0.35,
    "right_arm_joint2": -1.80,
    "right_arm_joint4": -1.70,
    "right_arm_joint6": -0.70,
    "right_arm_joint7": 0.25,
}
ARM_LIFT: dict[str, float] = {
    "right_arm_joint2": -1.20,
    "right_arm_joint4": -1.52,
    "right_arm_joint6": -0.55,
}
ARM_TRANSPORT: dict[str, float] = dict(ARM_LIFT)   # 搬运中臂保持收拢位（降重心）
ARM_PLACE_ABOVE: dict[str, float] = dict(ARM_LIFT)           # 底座已带到放置侧，保持抬升
# 落桌高度核算（R3 沉降口径）：抓持支撑偏移 = pregrasp 沉降 site 0.8062 −
# 静态杯底 0.750 ≈ 0.056m；要杯底 <= PLACE_REST_Z(0.754) 需 site <= 0.810，
# j4 保持 PREGRASP 的 -1.38（沉降 site 0.8062 -> 杯底 0.749，margin 5mm）。
ARM_PLACE_DOWN: dict[str, float] = {
    "right_arm_joint4": -1.38,
}

# ---- 夹爪 ----
# 右夹爪指关节名（statemachine 的 grip 开合量与释放判定引用）
_RFINGER = ("right_gripper_finger_joint1", "right_gripper_finger_joint2")
GRIPPER_OPEN: dict[str, float] = {"right_gripper_finger_joint1": 0.05,
                                  "right_gripper_finger_joint2": 0.05}
# 闭合目标 = (杯宽 0.050 + 0.0031 零位重叠 - 每指 2mm 余量 ×2) / 2 = 0.0246
# （R3 末档自制圆柱杯 r=0.025，见 assets/objects/mug_5/cup_fallback.xml）
GRIPPER_CLOSED: dict[str, float] = {"right_gripper_finger_joint1": 0.0245,
                                    "right_gripper_finger_joint2": 0.0245}

# ---- 各阶段插值时长（秒；NAVIGATE/TRANSPORT 由底座轨迹决定，不计入此表） ----
STAGE_DURATION: dict[str, float] = {
    "REACH_LIFT": 1.5,
    "REACH_TRAVERSE": 2.5,
    "REACH_DESCEND": 4.5,   # 降速：反作用 ∝1/T^2，压底座漂移（Q2）
    "GRASP": 1.2,        # 闭合 0.4s + 抓持确认保持
    "LIFT": 1.8,
    "PLACE_ABOVE": 1.8,
    "PLACE_DOWN": 1.8,
    "RELEASE": 0.8,
    "RETREAT": 2.5,
}

# ---- 阶段超时预算（模拟秒）----
STAGE_TIMEOUT: dict[str, float] = {
    "INIT": 2.0,
    "NAVIGATE": 20.0,
    "ALIGN": 8.0,
    "REACH": 18.0,
    "GRASP": 8.0,
    "LIFT": 4.0,
    "TRANSPORT": 12.0,
    "PLACE": 10.0,
    "RETREAT": 6.0,
}
TOTAL_TIMEOUT = 90.0  # 方案 4.3 总预算

# ---- 判据阈值（方案 4.3 / A5；S2 授权：臂阶段用 site 位姿+速度门，不用 0.05rad 关节门） ----
BASE_TOL_XY = 0.02          # m
BASE_TOL_YAW = 3.14159 / 60  # 3°
BASE_SETTLE_STEPS = 100     # 连续满足步数
ARM_SETTLE_VEL = 0.2        # rad/s：臂阶段完成判据（S1：0.57s 后暂态自然衰减，取严防门在暂态触发）
GRASP_SETTLE_S = 0.5
CUP_SLIP_TOL = 0.005        # 抓持确认：杯相对夹爪位移 < 5 mm
BASE_TRIM_MAX = 0.20        # GRASP/PLACE 入口底座补偿单次上限（m）
BASE_TRIM_TRIGGER = 0.008   # 残差 <=8mm 不动底座（Q3：减小拖杯窗口）
BASE_TRIM_MAX_TRIES = 2     # 补偿最多重试次数（N4 硬约束 a：trim 后残差门）
BASE_TRIM_RES_TOL = 0.008   # trim 收敛后 site-目标 xy 残差门（8mm；自制杯下探偏心容差 15mm）
BASE_TRIM_TOL = 0.008       # trim 段底座到位判据（比导航 2cm 严：残差闭环精度）
REST_STEPS = 200            # 连续 200 步静止
REST_VEL = 0.01             # m/s
POS_ERR_TOL = 0.05          # 水平位置误差 ≤ 5 cm
REST_Z_TOL = 0.02           # 杯底距桌面 ≤ 2 cm
UPRIGHT_TOL_DEG = 30.0
# PLACE_DOWN 落桌判定线：R3 末档自制杯的 bottom_site 即杯底（body 原点=杯底），
# 静态读数=桌面高 0.750，回归桌面+4mm 容差口径（旧 0.742 补丁针对旧杯 site 偏移，作废）。
PLACE_REST_Z = TABLETOP_Z + 0.004   # 0.754
