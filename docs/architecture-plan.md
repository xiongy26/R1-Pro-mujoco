# 星海图 Galaxea R1 Pro · MuJoCo 家庭场景仿真 —— 轻量架构方案

- 文档版本：v1.0（2026-10-07，architecture-design 出品，交 coding 实现 / code-review 审查）
- 工作区：`/home/xy/zcode/R1 Pro mujoco`（当前为空目录，已实地核实）
- 运行环境：miniconda base，Python 3.13.12，mujoco 3.14.0，numpy 可用（已实测 `python3 -c "import mujoco"` 通过）
- 需求来源：队长 Mika 派发（需求全文 + Business-Analyst 调研结论全文已随派发附上，本文直接引用）

---

## 1. 背景与目标

参考既有具身智能资料库（本机 `/home/xy/zcode/every-embodied/...` 资产），构建一个纯 Python + MuJoCo 3.14.0 的仿真演示工程：星海图（Galaxea AI）R1 Pro 轮式双臂人形机器人在家庭场景（客厅/餐厨）中完成一段无人值守的家务片段——移动到餐桌前、对准、抓取杯子、搬运并放置到目标位置。

目标读者与用途：本地演示 + 审查取证（离屏渲染帧 + 状态日志），不追求研究级控制精度，追求"资产合规、结构清晰、可一键复现"。

## 2. 需求拆解与验收标准

### 2.1 功能点拆解

| 编号 | 功能点 | 说明 |
|---|---|---|
| F1 | 机器人资产 MuJoCo 化 | 基于官方 URDF 的 MuJoCo 就绪资产，双 7 轴臂 + 4 自由度躯干 + 双平行夹爪 + 移动底座 |
| F2 | 平面移动底座 | 3 DOF（x/y 平移 + 偏航旋转），轮子仅作视觉（队长已裁决，见 6.3） |
| F3 | 家庭场景 | 地板 + 餐桌 + 沙发/柜子/灯具 ≥3 类家居 + 可抓杯子 ≥2 个 |
| F4 | 演示状态机 | 导航→对准→抓取→搬运→放置 全流程无人值守，日志报告成功/失败 |
| F5 | 双入口 | 无头验证入口（离屏渲染 + 日志）与 viewer 可视化入口 |
| F6 | 合规交付 | README（运行/依赖/许可）+ 第三方许可与署名文件齐全 |

### 2.2 验收标准（编码与审查对照用，逐条可验证）

| 编号 | 验收标准 | 验证方式 |
|---|---|---|
| A1 | `python3 run_demo.py --headless` 在本机 base 环境跑完，产出 `evidence/frame_*.png`（≥20 帧）与 `evidence/result.json`，且 `result.json` 中 `success == true` | 执行命令 + 检查产物；`python3 scripts/check_evidence.py evidence/result.json` 复核退出码 0 |
| A2 | 机器人 DOF 配置在 README 中明示为表格（部件→关节名→数量），并说明简化点（轮子视觉化、底座 3 DOF）及理由；`verify_assets.py` 实测输出 nq/nv/nu 与关节名清单，且与 README 表格一致 | `python3 scripts/verify_assets.py` 输出与 README 逐项对照 |
| A3 | 场景含：地板、餐桌、沙发、柜子、灯具（≥3 类家居）、2 个杯子（mug_5 为搬运目标，mug_6 为场景陈设）；俯视渲染帧可见全部元素 | T2 渲染 `evidence/scene_top.png` 人工/审查目检 + XML 中元素计数 |
| A4 | 状态机日志完整记录各阶段进入/退出事件（INIT/NAVIGATE/ALIGN/REACH/GRASP/LIFT/TRANSPORT/PLACE/RETREAT/DONE），最终判定基于物理量而非硬编码 | `result.json` 含 stage 时间线；`check_evidence.py` 用 `evidence/run_log.jsonl` 末段物理量复算判定 |
| A5 | 物理成功判据全部满足：目标杯放置后杯口中心水平距离目标点 ≤ 5 cm、杯底贴桌面（|Δz| ≤ 2 cm）、连续 200 步速度 < 0.01 m/s、杯子直立（杯轴与竖直夹角 ≤ 30°）、末端夹爪张开、全程无模型报错 | 同 A4 的复算脚本 |
| A6 | `python3 run_viewer.py` 可打开交互窗口（有显示环境时） | 人工启动目检 |
| A7 | 工作区内 LICENSES/ 含 galaxea_r1pro4mujoco 的 LICENSE + NOTICE（Apache-2.0 + NOTICE 条款），README 注明 Objaverse 杯子仅演示用途及来源 | 文件存在性 + 内容目检 |

失败重试口径：`run_demo.py` 默认单次确定性运行（固定随机种子、固定初始布局），不允许内部静默重试来"凑成功"；若物理失败则如实输出 `success: false` 与失败阶段。

## 3. 现状与前提假设

已实地核实的现状（2026-10-07）：

1. 工作区 `/home/xy/zcode/R1 Pro mujoco` 为空目录；本机无 ROS（不需要）。
2. `python3` = miniconda base 3.13.12，`mujoco` 3.14.0 导入正常。
3. 本地参考资产存在且结构已核实（只读，不改动原库）：
   - `.../asset/example_scene_xarm7.xml`：主 XML + `<include>` 组装范本（含 `<size memory="500M"/>`、RK4、noslip 设置可参考）。
   - `.../asset/tabletop/object/object_table.xml`：木纹餐桌（box 半尺寸 1.0×0.7×0.4，桌面高 0.8 m，含 3 个相机位）。
   - `.../asset/tabletop/object/floor_isaac_style.xml`：天空盒 + 棋盘格地板 + 平行光。
   - `.../asset/objaverse/mug_5/`（688 KB）、`mug_6/`（544 KB）：已转 MJCF 的杯子，freejoint + 视觉网格 group 2（contype/conaffinity=0）+ 凸分解碰撞网格 group 3，scale 0.12，含摩擦参数。
   - `plate_11.zip`（13 MB）本期不解压、不使用（保持工作区精简）。
4. 三个上游仓库 `git ls-remote` 全部可达（本次已核验 commit 存在）：FrankYanhanSun/galaxea_r1pro4mujoco、OpenGalaxea/GalaxeaManipSim、google-deepmind/mujoco_menagerie。

前提假设（若被 T1 实测推翻，走第 8 节对应降级路径）：

- H1：galaxea_r1pro4mujoco 的 model.py 用 `MjSpec.from_file(urdf)` 构建、仅依赖 mujoco+numpy，与本机 mujoco 3.14.0 兼容（调研标注"未在本机运行过"，T1 首要任务即实测）。
- H2：固定基座部分 nq=nv=nu=22（14 臂 + 4 躯干 + 4 夹爪指关节）；若夹爪实为每只 1 关节，则总数相应减 2。最终以 T1 实测为准，README 如实记录，不影响 A2 验收口径（A2 要求"明示"而非固定数值）。
- H3：本机有显示/GL 环境，viewer 可用；无头渲染按 EGL → osmesa 阶梯启用（见风险 R5）。
- H4：mug 在 scale 0.12 下的外形尺寸落在 0.05 m 夹爪行程可抓范围内；T3 编码阶段先用脚本打印杯子包围盒实测。

## 4. 方案设计

### 4.1 分层与模块划分

四层结构，单向依赖：入口层 → 控制与状态机层 → 场景组装层 → 资产层。

```
L1 入口层        run_demo.py（无头取证）/ run_viewer.py（可视化）/ scripts/*（校验与复核工具）
L2 控制与状态机   r1pro_demo/statemachine.py（任务状态机）
                 r1pro_demo/waypoints.py（示教关键帧：关节角字典 + 底座位姿序列）
                 r1pro_demo/controller.py（关节空间插值执行器 + 底座限速）
                 r1pro_demo/run_logger.py（JSONL 日志与 result.json 落盘）
L3 场景组装层     scripts/export_robot_xml.py（一次性：URDF→MjSpec 手术→导出 MJCF）
                 models/home_scene.xml（主场景，include 组装，机器人以生成的 XML include 进来）
                 r1pro_demo/build_model.py（编译 models/home_scene.xml → MjModel，提供命名 id 查询）
L4 资产层        assets/r1_pro/（官方 URDF + STL，复制自 galaxea_r1pro4mujoco）
                 assets/r1_pro/r1_pro_robot.xml（L3 生成的机器人 MJCF，含底座与执行器）
                 assets/objects/mug_5/ mug_6/（复制自本地资料库）
                 assets/scene_parts/（floor.xml、table.xml、furniture/sofa.xml、cabinet.xml、lamp.xml）
```

关键设计决策——机器人接入方式（默认路径 + 明确触发条件）：

1. 默认路径：`scripts/export_robot_xml.py` 用 `mujoco.MjSpec.from_file(r1pro.urdf)` 加载官方 URDF（照抄 galaxea_r1pro4mujoco model.py 的构建与 PD 伺服逻辑），在 MjSpec 里做三件手术——(a) 给机器人根 body 挂平面底座链（slide_x → slide_y → hinge_z 三级 body，轮子作纯视觉 geom 子节点）；(b) 追加 3 个底座执行器（位置伺服、低增益）；(c) 写入 home 关键帧（其 home pose 字典 + 底座原点）——然后 `spec.to_xml()` 导出为 `assets/r1_pro/r1_pro_robot.xml` 并设置好 meshdir。产物是纯 MJCF，可读、可审查、加载快。
2. 触发降级的条件：若 MjSpec 导出在 3.14.0 出现 mesh 路径或 attach 兼容问题且 2 轮修复无效，则改回 galaxea_r1pro4mujoco 原样的运行时构建方式（Python 直接 `MjSpec.from_file` 组装场景 spec 与机器人 spec），接口不变（`build_model.build()` 返回 MjModel），只换内部实现。两种路径对外契约完全一致，不影响后续切片。

### 4.2 工程目录结构（交付形态）

```
/home/xy/zcode/R1 Pro mujoco/
├── README.md                     # 运行方式、依赖、DOF 配置表、许可合规说明
├── requirements.txt              # mujoco==3.14.0、numpy（锁定本机已有版本）
├── run_demo.py                   # 入口1：无头仿真 + 离屏渲染 + 日志/取证
├── run_viewer.py                 # 入口2：交互 viewer
├── models/
│   └── home_scene.xml            # 主场景（include 组装 + keyframe）
├── assets/
│   ├── r1_pro/                   # 官方 URDF + meshes（复制），+ 生成的 r1_pro_robot.xml
│   ├── objects/
│   │   ├── mug_5/                # 搬运目标杯
│   │   └── mug_6/                # 场景陈设杯
│   └── scene_parts/
│       ├── floor.xml             # 改造自本地 floor_isaac_style.xml
│       ├── table.xml             # 改造自本地 object_table.xml（缩到家用尺寸、去相机）
│       └── furniture/
│           ├── sofa.xml          # 自研简单几何
│           ├── cabinet.xml       # 自研简单几何
│           └── lamp.xml          # 自研简单几何 + 点光源
├── r1pro_demo/
│   ├── __init__.py
│   ├── build_model.py
│   ├── statemachine.py
│   ├── waypoints.py
│   ├── controller.py
│   └── run_logger.py
├── scripts/
│   ├── export_robot_xml.py
│   ├── verify_assets.py          # T1 验收：加载+DOF清单+单帧渲染
│   ├── print_object_bbox.py      # T3 前置：打印杯子包围盒，核定可抓性
│   └── check_evidence.py         # A4/A5 复核：读 run_log.jsonl/result.json 复算判据
├── evidence/                     # 运行产物（png / run_log.jsonl / result.json），git 不强制
├── LICENSES/
│   ├── LICENSE-galaxea_r1pro4mujoco.txt   # Apache-2.0
│   ├── NOTICE-galaxea_r1pro4mujoco.txt    # 必须保留（该仓库带 NOTICE）
│   └── PROVENANCE.md            # 各资产来源仓库/本地路径/commit/许可证一览
└── docs/
    └── architecture-plan.md      # 本文档
```

### 4.3 核心流程（演示主循环，文字描述）

1. 启动：`build_model.build()` 编译 `models/home_scene.xml`；`reset()` 到 `home` 关键帧（底座在起点，双臂收拢 home pose，夹爪张开）；日志记 `INIT`。
2. NAVIGATE：底座 3 执行器跟踪从起点到桌前预抓取位姿的路径点序列（直线段 + 立方加速度过渡，线速度限幅 0.15 m/s、角速度限幅 0.4 rad/s）；到达判据：底座位姿误差 |Δx|,|Δy| ≤ 2 cm、|Δyaw| ≤ 3°，连续 100 步满足。
3. ALIGN：底座原微调对准杯子-夹爪连线方向，判据同上；日志记进入/退出与误差值。
4. REACH：右臂关节空间从 home 到 pre-grasp 关键帧（示教值，存 `waypoints.py`），五次多项式插值 2 s；判据：关节误差 < 0.05 rad。
5. GRASP：夹爪指关节目标从全开到闭合位（预标定值，留 5 mm 余量防挤压失稳），保持 0.5 s；抓持确认判据：杯子与任一指关节接触力 > 0 且杯子相对夹爪位移 < 5 mm。
6. LIFT + TRANSPORT：右臂带杯到抬起/搬运过渡关键帧（可选：底座小幅平移到放置位一侧），路径点插值同上。
7. PLACE：右臂到放置点上方关键帧 → 下降 → 夹爪张开 → 撤手；杯底触桌后 0.5 s 张爪。
8. RETREAT：右臂回 home，底座后退 0.3 m；状态机按 A5 全部物理判据结算，写 `result.json`（success、各阶段时间线、失败原因字段），日志收尾 `DONE/FAILED`。
9. 渲染：全程每 25 步（约 0.05 s 模拟时间）从 3 台固定相机（俯视/正面/桌面侧视）各出 1 帧 PNG；关键阶段切换点额外补帧。

任一阶段超时（模拟时间预算总计 90 s）或判据失败 → 直接进入 FAILED 结算，不重试。

### 4.4 数据流与失败判定

- 仿真步长 0.002 s；控制器每步更新 `data.ctrl`（22 个原始位置伺服 + 3 个底座伺服）。
- 判定所需物理量全部来自 `mjData`：杯子 freejoint 的 `qpos/qvel`（位置、姿态四元数、速度）、`data.contact`（杯-指接触）、夹爪关节角（指间距）。`check_evidence.py` 独立复算 A5 判据，防止状态机自身逻辑错误导致假成功。

## 5. 接口与数据契约

### 5.1 模块接口（Python 签名级约定）

```
r1pro_demo/build_model.py
  build(xml_path: str = "models/home_scene.xml") -> mujoco.MjModel
  class NamedModel:  # 封装 mujoco.mj_name2id 查询
      .joint_id(name) .actuator_id(name) .body_id(name) .geom_id(name) .site_id(name)
      .nq .nv .nu .joint_names() -> list[str]

r1pro_demo/waypoints.py
  HOME_JOINTS: dict[str, float]          # 关节名 -> 弧度（源自 galaxea_r1pro4mujoco home pose 字典，双臂收拢）
  BASE_START: tuple[float, float, float] # (x, y, yaw) 起点
  BASE_PREGRASP: tuple[float, float, float]
  BASE_PLACE: tuple[float, float, float]
  ARM_PREGRASP / ARM_LIFT / ARM_TRANSPORT / ARM_PLACE_ABOVE / ARM_PLACE_DOWN: dict[str, float]  # 右臂示教关键帧
  GRIPPER_OPEN / GRIPPER_CLOSED: dict[str, float]
  STAGE_DURATION: dict[str, float]       # 各阶段插值时长（秒）

r1pro_demo/controller.py
  class JointWaypointExecutor:
      def __init__(model, named, duration_s): ...
      def start(data, targets: dict[str, float]): ...   # 记录起点，启动插值
      def step(data) -> bool                            # 每仿真步调用，写 ctrl；返回是否完成
  def base_move_to(data, x, y, yaw, vmax=0.15, wmax=0.4) -> None   # 由状态机按段调用

r1pro_demo/statemachine.py
  class State(Enum): INIT NAVIGATE ALIGN REACH GRASP LIFT TRANSPORT PLACE RETREAT DONE FAILED
  class TaskStateMachine:
      def __init__(model, named, layout: SceneLayout): ...
      def step(data, t) -> tuple[State, dict | None]    # 返回当前状态与事件记录（或 None）
      .result() -> dict                                 # 结算 result.json 内容

r1pro_demo/run_logger.py
  class RunLogger:
      def log(self, record: dict) -> None               # 追加 JSONL
      def finish(self, result: dict) -> None            # 写 result.json
```

### 5.2 日志与产物契约

`evidence/run_log.jsonl` 每行一条 JSON：`{"t": 模拟秒, "state": "GRASP", "event": "enter|exit|tick", "base": [x,y,yaw], "mug5": [x,y,z], "grip": 指间距, "note": "可读说明"}`。

`evidence/result.json` 固定字段：

```
{
  "success": true|false,
  "failed_state": null | "GRASP",
  "failure_reason": null | "字符串",
  "stage_timeline": [{"state": "NAVIGATE", "t_enter": 1.2, "t_exit": 14.8}, ...],
  "final_mug5_pos": [x, y, z],
  "target_pos": [x, y, z],
  "checks": {"pos_err_m": ..., "rest_z_err_m": ..., "vel_ok": true, "upright_deg": ..., "gripper_released": true},
  "sim_time_s": ..., "wall_time_s": ..., "frames": <png 数量>
}
```

`check_evidence.py` 读这两个文件复算 A5 判据，全部通过且 `success == true` 时退出码 0，否则非 0。

### 5.3 命名契约（跨文件固定，编码阶段不得擅自改名）

- 底座关节：`base_slide_x`、`base_slide_y`、`base_hinge_z`；对应执行器同名前缀 `act_`。
- 杯子 body：`body_obj_mug_5`、`body_obj_mug_6`（沿用本地资产原名，避免改 include 文件）。
- 相机：`cam_top`、`cam_front`、`cam_side`。
- 目标放置点 site：`target_place_site`（可视化圆环 geom + site 各一）。
- home 关键帧名：`home`。

## 6. 技术选型与权衡（引用调研结论）

### 6.1 机器人层：galaxea_r1pro4mujoco（Apache-2.0 + NOTICE，匹配度：高）——直接复用

选它而非官方 GalaxeaManipSim 直连，理由引用调研结论：它是"已有人把官方 R1 Pro URDF 跑进 MuJoCo"的唯一现成方案——`MjSpec.from_file(urdf)` 加载（要求 mujoco>=3.6，本机 3.14.0 兼容）、附调好增益的 PD 位置伺服（22 执行器按惯量分组）、URDF 限位/速度限幅、命名 home pose 字典、viewer.py 与 verify.py 无头校验，依赖仅 mujoco+numpy。官方 GalaxeaManipSim 基于 SAPIEN，直接用需引整套 SAPIEN 栈，与"纯 Python + MuJoCo"验收项 A1 冲突；但其 `galaxea_sim/assets/` 内的完整版 r1pro.urdf（28 DOF 含 3 组转向+驱动轮、全套 STL）作为 R2 降级路径的备用资产来源保留。已核实两仓库均可 `git ls-remote`。

### 6.2 底座建模：借鉴 mujoco_menagerie `pal_tiago_dual`（Apache-2.0）——结构参考，不复制文件

选型引用调研结论：Menagerie 的 `pal_tiago_dual/` 是"轮式双臂机器人 + free joint 底座的标准 MJCF 范本"。本方案按队长裁决采用简化版：平面 3 DOF（2 slide + 1 hinge），轮子仅视觉 geom，不建滚动关节。理由：演示场景只需平面移动语义，滚动轮引入 6+ 个高转速关节会显著加大调参与稳定性成本，收益为零。备选（fixed base + 关键帧瞬移）见 R4 降级路径。固定基座版（galaxea_r1pro4mujoco 原始形态，nq=nv=nu=22）即是天然的第 3 级降级资产。

### 6.3 移动策略说明（对调研"建议用户决策项"的落实）

调研标注"移动底座简化策略（free joint vs 固定基座）建议用户决策"；队长已裁决：默认平面 3 DOF 移动底座，固定基座+瞬移列为降级备选写入风险项，不再询问用户。本方案遵照执行（见 R4）。

### 6.4 抓放策略：关节空间关键帧插值（自研逻辑，复用 home pose 数据）

引用调研建议："抓放建议优先用关节空间关键帧插值（home pose 字典已给好，手动示教 3-4 个 waypoint 即可，比双臂 IK 稳），IK 仅在需要泛化抓取位置时再上"。本场景杯子位置为固定常量（`scene_layout` 锁定），无需泛化，故不引入 mjctrl/diffik.py 的微分 IK（保留为后续扩展，不进本期）。mjctrl（Apache-2.0）仅在 README 致谢中提及思路来源。

### 6.5 场景与物体层：本地资料库直接复用 + 家具自研

- 地板 `floor_isaac_style.xml`、餐桌 `object_table.xml`：复制进 `assets/scene_parts/` 后小改（餐桌缩放至家用 1.2 m×0.8 m、桌面高 0.75 m；移除原相机，改用本方案 5.3 命名的相机；注意 include 内纹理相对路径需随目录结构调整，T2 验证加载）。
- 杯子 `mug_5`、`mug_6`：原样复制（freejoint + 视觉 group 2 + 凸分解碰撞 group 3 + 摩擦参数齐全，拿来即用）；两杯本就命名唯一，同场景 include 无冲突。满足"可抓物体（杯子）≥2 个"。
- 沙发/柜子/灯具：自研简单 MJCF（box/cylinder 组合 + 材质），静态 body 无关节，控制在每件 ≤40 行 XML。不采用 robocasa（调研已注明：依赖 robosuite 程序化生成、python3.13/mujoco3.14 兼容性未测、改造量中等、不建议本期采用）。
- 主场景组装：照抄本地 `example_scene_xarm7.xml` 的 `<include>` 模式 + `<size memory="500M"/>` 设置。

### 6.6 选型汇总表

| 层 | 选择 | 方式 | 许可合规动作 |
|---|---|---|---|
| 机器人 | galaxea_r1pro4mujoco 的 r1_pro 资产 + model.py 构建逻辑 | 复制 + 改造 | LICENSE+NOTICE 存 LICENSES/，PROVENANCE 记 commit |
| 底座结构 | pal_tiago_dual 范式（2 slide + 1 hinge + 视觉轮） | 借鉴不复制 | README 致谢 |
| 完整版备用资产 | GalaxeaManipSim `galaxea_sim/assets/` r1pro.urdf（sparse-checkout） | 降级备用 | Apache-2.0 署名 |
| 杯子/地板/餐桌 | 本地 every-embodied 资产库 | 复制 + 小改 | PROVENANCE 记来源路径；Objaverse 注明演示用途 |
| 家具 | sofa/cabinet/lamp | 自研 | 无 |
| 场景组装 | example_scene_xarm7 include 模式 | 借鉴模式 | — |
| 控制 | 关节空间关键帧插值 + 底座路径点 | 自研 | — |

## 7. 分阶段实施计划（4 个切片，串行依赖 T1→T2→T3→T4）

### T1 机器人资产就位并可校验

- 内容：clone galaxea_r1pro4mujoco 至临时目录（记录 commit）；复制 r1_pro 资产 + LICENSE/NOTICE；编写并运行 `scripts/export_robot_xml.py`（URDF→MjSpec 手术：挂平面底座 + 3 底座执行器 + home 关键帧→导出 MJCF）；`r1pro_demo/build_model.py` 最小版；`scripts/verify_assets.py`。
- 验证命令与判据：
  1. `python3 scripts/export_robot_xml.py` 退出码 0，生成 `assets/r1_pro/r1_pro_robot.xml`；
  2. `python3 scripts/verify_assets.py` 退出码 0，打印 nq/nv/nu、全部关节名与执行器名清单，断言：nq == nv；包含 14 个臂关节、4 个躯干关节、≥2 个夹爪关节、3 个底座关节；渲染 1 张机器人近景 PNG 到 `evidence/robot_closeup.png`（非全黑）；
  3. README DOF 表初版生成（以实测为准）。
- 依赖：无（首切片）。上游失败走 R1/R2 降级。

### T2 场景组装

- 内容：`assets/scene_parts/`（floor/table/furniture 三件）+ 杯子复制与路径修正 + `models/home_scene.xml` 组装（3 相机、target_place_site、home 关键帧含完整 qpos）。
- 验证命令与判据：
  1. `python3 -c "from r1pro_demo.build_model import build; build()"` 退出码 0（模型可编译，无 include/纹理路径错误）；
  2. `python3 scripts/verify_assets.py --scene` 渲染 `evidence/scene_top.png`、`scene_front.png`，目检含地板/餐桌/沙发/柜子/灯具/双杯（对应 A3）；
  3. 静置测试：`python3 run_demo.py --mode settle --steps 1500`——只复位不控制，1.5 s 后两杯均静止在桌面（|v| < 0.01 m/s、未穿透），机器人 home 姿态未发散（各关节 |q| 在限位内）。
- 依赖：T1。

### T3 控制与演示状态机

- 内容：`waypoints.py`（viewer 内人工示教右臂 5 个关键帧 + 底座 3 个位姿 + 夹爪开合值）、`controller.py`、`statemachine.py`、`run_logger.py`、`run_demo.py --mode task`、`scripts/print_object_bbox.py`。
- 前置实测：`python3 scripts/print_object_bbox.py` 打印 mug_5 包围盒与夹爪闭合直径对比，确认行程可抓（不可抓走 R3 降级）。
- 验证命令与判据：
  1. `python3 run_demo.py --headless --out evidence` 跑完，`evidence/result.json` 生成；
  2. `python3 scripts/check_evidence.py evidence/result.json` 退出码 0（A4/A5 全判据复算通过）；
  3. 稳定性口径：连续 3 次运行 success 均为 true（确定性运行，应全同）。
- 依赖：T2。本切片工作量最大（关键帧示教），允许 2 轮调参迭代；仍失败时按 R3/R4 处理而非无限调参。

### T4 渲染取证完善 + README 与许可合规

- 内容：`run_demo.py` 渲染完善（3 相机 × 每 25 步，关键阶段补帧，可选合成 GIF 但不作为验收项）；`run_viewer.py`；README（运行方式、依赖、DOF 配置终表、简化声明、许可合规、致谢）；LICENSES/PROVENANCE.md 终版。
- 验证命令与判据：
  1. `python3 run_demo.py --headless --out evidence` 后 `evidence/` 内 PNG ≥ 20 张且非全黑（脚本统计像素方差）；
  2. `python3 run_viewer.py` 有显示环境下人工确认可开窗（A6）；
  3. A7 文件清单核对：LICENSES/ 四项齐全，README 含 Objaverse 演示用途声明；
  4. 全新顺序复跑：`export_robot_xml → verify_assets → run_demo --mode settle → run_demo --headless → check_evidence` 一条龙退出码全 0（可复现性终验）。
- 依赖：T3（README 的 DOF 表与 result 样例需 T3 定稿；许可文件可在 T1 后随时就位）。

里程碑口径：T1 完成即"机器人可见可校验"，T2 完成即"家庭场景成立"，T3 完成即"验收主链 A1/A4/A5 打通"，T4 完成即全验收项关闭、可交付。

## 8. 风险与缓解（含降级触发条件）

| 编号 | 风险 | 概率/影响 | 缓解与降级路径（触发条件明确） |
|---|---|---|---|
| R1 | galaxea_r1pro4mujoco clone 失败或仓库结构与其 README 不符 | 低/高 | 网络已达（已 ls-remote 核验）。clone 失败改用 codeload zip 直下；仍失败→R2 整体切换。复制时记录 commit 到 PROVENANCE |
| R2 | URDF→MjSpec 在 3.14.0 编译/导出失败（H1 被推翻），2 轮修复无效 | 中/高 | 降级 A：改运行时 MjSpec 组装（不落盘 XML），接口不变；降级 B：从 GalaxeaManipSim sparse-checkout 仅取 `galaxea_sim/assets/` r1_pro 目录，自行完成 URDF→MJCF（menagerie tiago_dual 作结构范本）。T1 内完成裁决，不带病进 T2 |
| R3 | 夹爪行程 0.05 m 抓不住 mug（调研未验证项，本地 plate_11.zip 同样未解压验证） | 中/中 | 编码前置实测：`print_object_bbox.py` 输出杯身外径 vs 夹爪开口。降级顺序：mug_5→mug_6→mug scale 0.12→0.10（PROVENANCE 注明缩放）→自制圆柱杯 MJCF（last resort，A3 仍满足"杯子"语义）。 grasp site/闭合余量同步微调 |
| R4 | 平面移动底座不稳（重心高，加减速倾覆/打滑） | 中/高 | 预防：速度限幅 0.15 m/s、立方加减速、底座碰撞 geom 适当加大加低摩擦系数标定、躯干臂 transport 姿态收拢降重心。触发降级条件：调参预算（2 轮）后成功率仍 < 100%（确定性场景应全成）→ 降级为"固定基座 + 关键帧瞬移"（队长已批准的备选）：底座关节锁定，NAVIGATE/ALIGN 改为 home/place 两个预设关键帧直切，其余阶段不变，README 明示该简化 |
| R5 | 无头离屏渲染 GL 不可用（EGL/osmesa 缺失） | 低/中 | 阶梯：`MUJOCO_GL=egl` → `MUJOCO_GL=osmesa`（`pip install mujoco-osmesa` 不需要，conda/apt 装 libosmesa）→ 隐藏窗口 glfw。全失败时 A1 的 PNG 项受阻：以 `--render off` 出全量日志 + result.json 先行交付，PNG 项挂起上报队长（不静默跳过） |
| R6 | include/纹理相对路径断链（复制资产后路径基准变为主 XML 目录） | 高/低 | 已识别：MuJoCo 按主 XML 目录解析资产路径。复制时保持 `assets/` 内相对结构，或统一改写 file 路径；T2 判据 1 即专测此项 |
| R7 | 复用仓库代码 API 与 mujoco 3.14 不兼容（3.x 间 MjSpec API 有演进） | 低/中 | 仅复制其模型构建思路与参数（KP/KV 分组、home pose），实际代码按 3.14 文档重写小片段；兼容性问题属常规修复，不触发 R2 |
| R8 | 关键帧示教收敛慢（T3 超时） | 中/中 | 示教顺序固化：先底座→再 pre-grasp→逐帧推进；每帧用 viewer 手调 + `--mode goto --stage X` 单阶段验证，避免全链路反复跑。T3 卡壳超 5 轮按小队政策升级 Escalation-Engineer |

## 9. 待确认清单（均已有默认值，不阻塞派发）

1. 【缺开源参考调研】不适用——Business-Analyst 调研结论已随派发全文交付，本方案已引用（第 6 节）；无冲突项。
2. H2 夹爪指关节总数（4 或 2）——T1 实测回填 README，A2 验收口径不受影响（要求"明示"而非预设数值）。
3. H4 mug 可抓尺寸——T3 前置实测（`print_object_bbox.py`），降级链 R3 已定。
4. 单臂 vs 双臂搬运——默认右臂单臂抓取单杯（调研建议的关键帧路线本身即为单臂路线）；双臂协调不作为本期验收项，见 Out of scope。若队长要求双臂，需重开方案变更而非现场改。
5. viewer 环境假设 H3——若目标演示机无显示环境，A6 项届时按 R5 口径处理。

## 10. Out of scope（本期明确不做）

1. 双臂协调搬运 / 双杯同时抓放。
2. 视觉感知抓取（相机仅用于渲染取证；不用头部 Realsense link 做感知闭环）、VLA/策略模型接入。
3. 微分 IK / 操作空间控制（mjctrl 路线，仅留扩展位）。
4. robocasa 高保真餐厨场景、Objaverse 大批量物体导入（plate_11.zip 不解压）。
5. 真实滚动轮动力学、转向-驱动轮组建模（完整 28 DOF 版）。
6. 训练/强化学习、域随机化、多场景变体、参数化场景生成。
7. SAPIEN / robosuite / ROS 任何依赖引入。
8. 跨平台/Windows 适配、性能优化（帧率无指标要求）。

---

交接声明：本方案为架构交付物，未编写、不修改任何业务实现代码。方案经队长确认后，请按第 7 节切片顺序派发 `coding`（T1 起步）与 `code-review`（每切片验收对照第 2.2 节）。本文档引用的全部外部事实（仓库存在性、本机环境、本地资产结构）均已实地核验，未核实项已在 H1–H4 与第 8/9 节显式标注。
