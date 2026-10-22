# 星海图 Galaxea R1 Pro · MuJoCo 家庭场景仿真

基于 **MuJoCo WASM + Three.js** 的浏览器居家仿真：星海图（Galaxea AI）R1 Pro
在约 244 m² 的**两卧一书房、客厅、一厨两卫及生活阳台**中展示跨房间导航与六个房间的杯子归位家务，客厅保留双手扫地和沙发收纳，桌面整理及打印移入书房。物理引擎、模型
与控制器在浏览器本地运行，无需 Python 仿真后端或外部 CDN。
原 Python 入口保留用于模型导出和参考验证。

架构方案见 `docs/architecture-plan.md`；资产来源与许可合规见 `LICENSES/PROVENANCE.md`。

## 快速开始

运行浏览器版（Python 仅提供静态文件，也可用同等静态 HTTP 服务）：

```bash
python3 serve_web.py --port 8097
# 浏览器打开 http://127.0.0.1:8097/web/
```

页面默认“逐室家务”，机器人进入厨房、两卫、两卧和书房，实际夹取、搬运并放稳六个杯子后返回客厅。另有八区巡回、房间独立视角、客厅单项家务、暂停/继续、重置与速度控制。
新增全场景导航：选择房间、清洁工具区或待命区，或展开全屋地图点击空地，即可从当前位置自动规划路线，保留当前打扫结果。扫地流程会实际取用扫帚和簸箕，完成后送回固定位置再返回待命区。
户型、能力边界和验证命令见 [全屋仿真说明](docs/whole-home.md)。
场景包含扫帚、簸箕、10 份地面碎屑、桌面杯子/水瓶/积木、沙发玩具/遥控器/书本、
书房双层置物架和沙发旁的收纳篮。桌面和沙发物品通过真实接触搬运；扫帚在双侧接触确认
后启用握持锁紧辅助，刷头与碎屑仍由碰撞和地面支持力推进。所有物品在任务中由
MuJoCo 计算位姿，底座仍采用平面 3 DOF 示教伺服。
在线规划、观测接口和当前限制见 [在线规划说明](docs/online-planning.md)。
详细说明和测试见 [浏览器仿真文档](docs/wasm-home.md)。

```bash
node scripts/test_home_chores.mjs       # 六个房间的物理搬运与放置验收
python3 scripts/check_home_chores_browser.py # 启动服务后，Chrome + Playwright 完整流程验收
```

### 原 Python 参考入口

环境要求：Linux x64，Python 3.13（miniconda base 实测），MuJoCo 3.14.0 + numpy（见
`requirements.txt`，本机 base 环境已装齐，无需额外安装）。无 ROS、无 SAPIEN 依赖。

```bash
# 入口 1：无头验证（约 1~3 分钟），产出 evidence/frame_*.png + run_log.jsonl + result.json
python3 run_demo.py --headless

# 入口 2：交互 viewer 可视化（需有显示环境）
python3 run_viewer.py
```

模型重导出与坐标回归检查（无需显示环境）：

```bash
python3 scripts/export_robot_xml.py
python3 scripts/check_robot_alignment.py
```

导出时保留 URDF 固定连杆层级（`fusestatic=False`），避免编译后序列化丢失
轮子、肩座、相机与夹爪的累计变换。坐标检查在两个场景的三种姿态下逐一对照
原始 URDF 的 68 个网格，仅允许项目底座整体抬高 2 cm。

无头运行完成后复核物理判据（A4/A5 独立复算，退出码 0 即全部通过）：

```bash
python3 scripts/check_evidence.py evidence/result.json
```

其他模式：

```bash
python3 run_demo.py --mode settle --steps 1500   # 场景静置稳定性测试（T2）
python3 run_demo.py --mode goto --stage PREGRASP # 单阶段示教验证（调参辅助）
python3 run_demo.py --headless --render off      # GL 不可用时仅出日志与 result.json
```

## 机器人 DOF 配置（A2）

机器人根 body（base_link）经 `scripts/export_robot_xml.py` 手术挂接平面底座链，
总自由度与关节名如下（与 `python3 scripts/verify_assets.py` 实测输出一致口径）：

| 部件 | 关节名 | 数量 | 类型 |
|---|---|---|---|
| 移动底座 | `base_slide_x` `base_slide_y` `base_hinge_z` | 3 | 2 平移 + 1 旋转（平面 3 DOF） |
| 躯干 | `torso_joint1` ~ `torso_joint4` | 4 | 旋转 |
| 左臂 | `left_arm_joint1` ~ `left_arm_joint7` | 7 | 旋转 |
| 右臂 | `right_arm_joint1` ~ `right_arm_joint7` | 7 | 旋转 |
| 左夹爪 | `left_gripper_finger_joint1/2` | 2 | 滑动（各 0~0.05 m） |
| 右夹爪 | `right_gripper_finger_joint1/2` | 2 | 滑动（各 0~0.05 m） |
| **合计** | | **25** | nq = nv = nu = 25（含 25 个位置伺服执行器 `act_<joint>`） |

简化点与理由：

1. **轮子纯视觉**：URDF 中轮/转向连杆（`steer_motor_link1-3`、`wheel_motor_link1-3`）
   本为 fixed link，导出时关闭其碰撞 geom。演示只需平面移动语义；滚动轮引入
   6+ 个高转速关节，调参与稳定性成本高、收益为零（方案 6.2）。
2. **底座 3 DOF（2 slide + 1 hinge）**：无 z 自由度，底座悬浮高度由导出时的
   clearance 常量固定。范式借鉴 mujoco_menagerie `pal_tiago_dual`（未复制文件）。
3. **抓放走关节空间关键帧插值**：杯子位置为固定常量，无需 IK（方案 6.4）；
   双臂协调本期不做，仅右臂单臂。
4. 机器人 body 全部 `gravcomp=1`（沿用上游调参），场景物体（杯子）正常受重力。

## 场景布局

家庭场景（`models/home_scene.xml`，include 组装）：棋盘格地板、木纹餐桌
（1.2 m × 0.8 m，桌面顶高 0.75 m）、沙发、矮柜、落地灯、两个杯子、目标放置点
绿色圆环（`target_place_site`）。三台取证相机：`cam_top`（俯视）、`cam_front`
（正面）、`cam_side`（桌面侧视）。

- 搬运目标杯：初始在桌面 (1.62, 0.05)。按方案 R3 降级链末档为**自制圆柱杯**
  （半径 25mm、高 90mm，几何依据见 `LICENSES/PROVENANCE.md`；占用 `body_obj_mug_5`
  契约名，原 Objaverse 杯网格因夹爪开口间隙不足不再上桌）。
- `mug_6`：场景陈设（Objaverse 杯），初始在桌面 (2.35, -0.28)。
- 目标放置点：(1.62, 0.33)，即杯子横移 28 cm。

## 演示流程与成功判据（A4/A5）

状态机：`INIT → NAVIGATE → ALIGN → REACH → GRASP → LIFT → TRANSPORT → PLACE →
RETREAT → DONE/FAILED`，任一阶段超时或判据失败即如实进入 FAILED，不做内部重试
（确定性运行：固定布局、固定关键帧、无随机性）。

物理成功判据（由 `scripts/check_evidence.py` 读 `evidence/run_log.jsonl` 末段
独立复算，不信任状态机自报）：

- 放置后杯子水平位置误差 ≤ 5 cm；
- 杯底贴桌面（|Δz| ≤ 2 cm）；
- 连续 200 步速度 < 0.01 m/s；
- 杯子直立（杯轴与竖直夹角 ≤ 30°）；
- 末端夹爪张开；
- 全程无模型物理警告。

产物说明：`evidence/frame_*.png`（三相机轮换 + 阶段切换补帧）、
`evidence/run_log.jsonl`（阶段事件与物理量 tick）、`evidence/result.json`
（success / stage_timeline / checks 等，契约见方案 5.2）。

## 工程结构

```
run_demo.py            入口1：无头仿真 + 离屏渲染 + 取证
run_viewer.py          入口2：交互 viewer
models/home_scene.xml  主场景（include 组装 + home 关键帧）
models/robot_only.xml  单机器人校验场景（T1）
assets/r1_pro/         官方 URDF + meshes + 生成的 r1_pro_robot.xml
assets/objects/        mug_5 / mug_6（Objaverse 转 MJCF，仅演示用途）
assets/scene_parts/    floor / table / furniture（sofa、cabinet、lamp）
r1pro_demo/            build_model / statemachine / waypoints / controller / run_logger / render
scripts/               export_robot_xml / verify_assets / print_object_bbox / pose_probe / check_evidence
LICENSES/              Apache-2.0 LICENSE + NOTICE + PROVENANCE.md
docs/architecture-plan.md  架构方案
```

## 已知限制（重要）

**模型坐标修复后，原抓取关键帧与沉降标定需要重新验证**：旧数据基于固定连杆
变换丢失的模型产生，不能作为修复后模型的抓取成功证据。当前坐标回归及场景
加载/渲染检查已通过，完整搬杯流程尚未重新标定与验收。
此限制针对原 Python 控制流程；浏览器版使用修复模型重新求解的姿态与指腹接触
模型；当前清洁任务的独立验收产物位于 `evidence/cleaning/`。

**抓取段为开环位置伺服 + 沉降标定裕度设计，无重力前馈**：

- 全部臂型关键帧（`r1pro_demo/waypoints.py`）以**物理沉降标定**为准
  （`scripts/calibrate_settle.py`，数据 `evidence/selftest/settle_calibration.json`），
  位置伺服无前馈，名义 ctrl 与物理稳态差 0.2~0.4 rad（重力下垂），成功依赖该标定；
- 接近轨迹为三段式（原地抬臂 → 高位横移 → 垂直下探），执行器干跑自证
  （`scripts/selftest_path_clearance.py` → `evidence/selftest/dry_run.json`）实测：
  **抬臂段全程零接触、底座漂移 5.4mm（闭环内）**；但**横移末段至下探段存在
  爪体-杯沿擦碰**（首触 t=4.352s 位于横移末段，接触点 z=0.84 恰为杯沿，
  穿透 -40μm，实测杯位移 34.6mm，超出 5mm 自证判据），可致
  `run_demo.py --headless` 以 REACH/GRASP FAILED 收场——状态机会如实报告
  `result.json` 的 `success:false` 与失败阶段，不做任何内部重试；
- j3（开口平面旋向）对齐横移方向的理论解已被探索，因构型空间整体重排未能在
  授权迭代内收敛，标定数据见 `evidence/selftest/settle_calibration.json`；
- 后续改进方向：微分 IK / 视觉闭环 / j3 开口对齐的完整标定迭代（均超出本期
  Out of scope，见 `docs/architecture-plan.md` 第 10 节）。

## 许可与致谢

- 机器人资产：[galaxea_r1pro4mujoco](https://github.com/FrankYanhanSun/galaxea_r1pro4mujoco)
  （Apache-2.0，含 NOTICE，均保留于 `LICENSES/`）；上游资产衍生自
  OpenGalaxea/GalaxeaManipSim（见 NOTICE）。
- 杯子/地板/餐桌：本地具身智能资料库改造（见 `LICENSES/PROVENANCE.md`）；
  杯子源自 Objaverse，**仅用于本地仿真演示用途**。
- 底座建模范式借鉴 [mujoco_menagerie](https://github.com/google-deepmind/mujoco_menagerie)
  `pal_tiago_dual`（Apache-2.0）；关节空间插值思路致谢 mjctrl（Apache-2.0）。

### 大型 3D 打印机与缺失置物架

桌面整理和整套家务会检查是否已有双层置物架；缺少时先前往大型 FDM 打印机，
发送打印任务、等待冷却及机柜门打开，夹住打印件手柄，从热床抬起并搬到收纳台，然后继续整理。
页面可单独选择“打印并取出置物架”，切换“打印机”视角；勾选“已有合适置物架”
可验证跳过打印的分支。打印状态、进度和操作记录在侧栏显示。打印机采用封闭工业机柜，包含透明铰链门、
XY 导轨和皮带、Z 轴丝杆、带散热片和风扇的打印头、可调平热床、卷绕线轴、
送丝管、拖链、通风口及随状态变化的控制屏。取件运输绕开扫帚，放置轨迹经过物理标定，安装后检查
打印件实际位置与稳定性。

制造是 16 秒的加速演示，不模拟熔融材料或真实打印机通信。制造期间打印件固定且
不参与碰撞，冷却后启用自由刚体和完整碰撞；取件不使用握持锁紧或物体位姿跟随。
夹持必须有双侧接触，抬升至少 5 cm 并保持 1 秒；安装检查位置、直立姿态和速度。
打印件是项目内参数化建模的原创双层架，尺寸约 40 × 60 × 29 cm（含取件手柄）。

```bash
node scripts/test_web_sim.mjs print desk all
python3 scripts/check_printer_browser.py
```
