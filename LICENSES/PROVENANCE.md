# 资产来源与合规说明（PROVENANCE）

本文档记录工作区内全部第三方资产的来源、版本、许可与改动手续。

## 1. 机器人资产：galaxea_r1pro4mujoco

- 上游仓库：<https://github.com/FrankYanhanSun/galaxea_r1pro4mujoco>
- 锁定 commit：`8b708f31f299eeb90404db1497b30ce44f7b8544`（clone 于 2026-10-07）
- 许可：Apache-2.0（含 NOTICE，NOTICE 要求保留——已存
  `LICENSES/LICENSE-galaxea_r1pro4mujoco.txt` 与 `LICENSES/NOTICE-galaxea_r1pro4mujoco.txt`）
- 复制内容：`r1_pro/robot.urdf` → `assets/r1_pro/robot.urdf`；`r1_pro/meshes/` →
  `assets/r1_pro/meshes/`（未修改任何 mesh/URDF 内容）
- 代码复用说明：`scripts/export_robot_xml.py` 中的 home pose 字典
  （HOME_QPOS_BY_JOINT）、按有效惯量分组的 PD 伺服参数（kp/kv/damping/armature）、
  URDF 限位读取方式，均复制自上游 `model.py` 并按本工程接口改名（执行器命名
  `act_<joint>`，方案 5.3 契约）；模型构建改经 MjSpec 手术导出 MJCF。
- 本工程生成的 `assets/r1_pro/r1_pro_robot.xml` 由 `scripts/export_robot_xml.py`
  一次性生成，文件尾部含来源注释。

## 2. 杯子与场景参考：本地具身智能资料库（every-embodied）

- 来源路径（只读参考库，未修改原库任何文件）：
  `/home/xy/zcode/every-embodied/06-策略抓取或抓取VLA/大模型控制、VLA、VLM/04mujoco复现ACT、Pi0、SmolVLA/asset/`
- 复制与改动：
  - `objaverse/mug_5/`（model_new.xml + visual/ + collision/）→ `assets/objects/mug_5/`，
    改动三处：mesh/texture 路径改写为相对主场景 `meshdir=../assets` 的形式；
    body 写入初始位姿 `pos="1.62 0.05 0.803"`（场景布局常量）；
    **mesh scale 0.12 -> 0.11（含 site 同步缩放）**——方案 R3 授权的降级路径：
    scale 0.12 时杯身碰撞宽 97.2 mm 超出夹爪最大开口 96.9 mm，无法抓取；
    0.11 下杯宽 89.1 mm，留 7.8 mm 抓取余量（2026-10-07 审查实测口径）。
  - `objaverse/mug_6/` → 同上（路径与初始位姿 `pos="2.35 -0.28 0.793"`），
    **未缩放**（场景陈设，无需可抓）。
  - `tabletop/object/object_table.xml` → `assets/scene_parts/table.xml`：缩放至家用
    1.2 m × 0.8 m、桌面顶高 0.75 m、移除原相机、纹理路径改写。
  - `tabletop/mesh/light_wood_v3.png` → `assets/scene_parts/light_wood_v3.png`（原样复制）。
  - `tabletop/object/floor_isaac_style.xml` → `assets/scene_parts/floor.xml`：
    根元素改 `<mujocoinclude>`、visual 设置移交主场景。
  - `example_scene_xarm7.xml`：仅借鉴"主 XML + 顶层 include 组装 + `<size memory>`"模式，未复制。
- 物体内容说明：mug_5/mug_6 为 Objaverse 物体（已转 MJCF 格式，含凸分解碰撞网格），
  本工程仅将其用于本地仿真演示（demo/教学用途），不用于任何商业再分发。
  **R3 降级链末档（2026-10-07 修复轮 4）**：夹爪最大开口 96.9mm 与 scale 0.11 杯宽
  89.1mm 的每侧间隙仅 3.9mm，无闭环下探的厘米级偏心必然犁撞杯口沿（scale 0.10
  亦仅 7.9mm < 8mm 路径间隙自证线，几何证明见 evidence/selftest/path_clearance.json）。
  搬运目标杯按方案 8.R3 末档改为**自制圆柱杯**
  （assets/objects/mug_5/cup_fallback.xml，半径 25mm、高 90mm、约 159g，
  沿用 body_obj_mug_5 等全部契约命名）；原 Objaverse mug_5 网格保留在库但不再
  include，mug_6 仍为 Objaverse 陈设杯（scale 0.12，未缩放）。
  **质量声明（修复轮 5）**：视觉 geom 已显式 mass="0"（MuJoCo 会对其叠加默认
  密度 1000，曾使杯体实际 335.8g）；碰撞 geom density=900，杯体质量 ≈159g，
  与设计一致。杯体初始位姿与 home 关键帧均为 z=0.75（body 原点=杯底，静态
  无自由落体）。臂型/门限均以物理沉降标定为准（scripts/calibrate_settle.py，
  结果 evidence/selftest/settle_calibration.json），名义 FK 值仅作参考。
- `objaverse/plate_11.zip` 未解压、未复制、未使用。

## 3. 结构借鉴（未复制文件）

- `google-deepmind/mujoco_menagerie` 的 `pal_tiago_dual/`：移动底座
  "平面关节 + 视觉轮"建模范式的结构参考（本工程简化为 2 slide + 1 hinge）。
  Apache-2.0。README 致谢。
- `mjctrl`（kevinzakka，Apache-2.0）：关节空间插值思路致谢；本期未引入其代码。

## 4. 自研内容（无第三方许可义务）

- `assets/scene_parts/furniture/sofa.xml`、`cabinet.xml`、`lamp.xml`：简单几何组合。
- `assets/props/mug.obj`、`bottle.obj`、`vase.obj`、`print.obj`：由
  `scripts/build_web_scene.py`
  程序化生成的旋转曲面网格（杯子带把手、水瓶带瓶肩瓶口、花瓶轮廓、打印件小花瓶），无外部来源。
- `r1pro_demo/` 全部 Python 模块、`run_demo.py`、`run_viewer.py`、`scripts/` 全部脚本。

## 5. 已知简化声明（与方案一致）

- 轮子纯视觉：URDF 中轮/转向连杆本为 fixed link，导出时关闭其碰撞 geom。
- 移动底座为平面 3 DOF（2 slide + 1 hinge），无滚动/转向关节动力学。
- 抓放为右臂单臂、关节空间关键帧插值，无 IK、无感知闭环。
