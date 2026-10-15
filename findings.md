# 排查发现

- 主交付为 web/model/home.xml；生成源为 scripts/build_web_scene.py 与 scripts/home_layout.py。
- 当前讨论未包含已完成修复；此前运行因服务错误停止。
- 保留既有房间、任务坐标及机器人控制契约，优先修复实际几何问题。
- 旧场景主要问题不在静态穿模（AABB 审计仅墙角相交），而在建模不合理：马桶部件悬空、
  花洒立柱离地悬空、厨房只有一排孤岛台面（无靠墙橱柜/水槽/灶台/冰箱）、12 张 identical 小桌
  承担家务台、走廊空旷、大部分柜体无门缝拉手等细节。
- 任务契约：6 个杯位与 0.75 m 台面高度不可动（chore IK 共用一组一致计划）；
  chore_<room>_storage 几何名被 simulation.js 支撑接触检查引用；nav 障碍取自 contype≠0 几何。
- 本环境 scipy 与原 plans 生成环境不一致：完整 build 的 desk_cup transfer_path IK 断言失败
  （dist 0.00167<0.004 过、angle 0.083>0.07 挂），为预存问题；用 --scene-only 重建几何即可，
  poses.json 逐字节未变（杯位契约自动保持）。
- 预存测试失败（在任务基线 662f9e3 上同样失败，与本任务无关）：
  test_web_sim.mjs print/desk/all（打印件上架闭环超时）、test_cleaning_lifecycle.mjs
  （第 8 遍清扫刷头贴地自碰 broom_shaft×right_pad2 超时）。
- 作者自己提交的 evidence/result.json 亦为 success:false（swing gate），佐证 print 类任务
  在原作者环境也未通过。
- 抓取前姿态怪异（Mera 10-14 截图反馈）根因：chore_seeds 的 IK 躯干正则过弱（.025，且参考
  “home”姿态含前平举臂），解出躯干后仰 ~72°（torso_joint2≈-1.26）的弓背抓取；travelPose
  行进姿态定义为双臂前平举（arm_joint1=0），观感同样异常。修复：自然起始姿态（直立躯干+垂臂
  收肘）+ 躯干直立回拉（.05*q[:4]），travelPose 改垂臂收肘，对准阶段加 16cm 弧线抬手。
  仅重解 chore_<room> 与 dustpan 计划（--scene-only 可重算）；desk/sofa 计划沿用旧解
  （完整 build 在本环境挂预存断言），其演示链路另有预存 print 超时问题。
- 上一会话（429 中断）已提交上述修复（a02a649）；本会话复核：--scene-only 重建与已提交
  poses.json 逐字节一致；7 项契约 .mjs 测试全 PASS；浏览器实跑全屋任务逐阶段截图正常。
  test_web_sim sweep 与 test_cleaning_lifecycle 两个长回归结果见 progress.md（对照预存失败）。
- sweep 长回归同树 A/B（仅回退 poses.json+simulation.js 两文件到修复前）：
  修复前 5 遍收集完全部碎屑（遍数动态：simulation.js:385 收集完即跳过剩余遍），送回扫帚
  导航成功，但最后“撤开夹爪”回收臂阶段闭环超时停止；修复后 7 遍收集完，同一导航阶段
  路径检查报 broom_stand_left_cheek_1×机械臂碰撞。临时探针实测（scratch 采样态）：失败时
  基座尚在目标点 8cm 外（-2.11,-3.24），机器人未命名碰撞体（‘emsc’，全部机体碰撞几何
  均未命名，无法定位到具体连杆）与 broom_stand_left 围栏真实重叠 39mm——是真实碰撞而非
  毫米级蹭碰，放置阶段的 .003 容差豁免（已在树上试过）无效，已回退。结论：新行进姿态下
  扫帚归位的接近路径需要单独重调（回程携带姿态或让基座提前停靠改由手臂插入），两个版本
  的收尾失败均为预存（基线 662f9e3 时代 test_web_sim 即失败）；不再追，数据留档于此。
