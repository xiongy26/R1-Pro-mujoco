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
