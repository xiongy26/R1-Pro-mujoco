# 工作记录

- 2026-10-14：读取任务、扫描讨论，确认继续修复家庭场景；开始截图和几何排查。
- 2026-10-14：新增 scripts/audit_scene.py（分房间截图 + 静态几何 AABB 穿模审计）。
- 2026-10-14：重建全屋几何（home_layout.py / build_web_scene.py）：
  厨房 L 形靠墙橱柜+水槽灶台+冰箱+高柜，卫浴落地马桶/接地花洒/镜柜/玻璃挡水，
  家务台改为连体餐边柜（杯位与台高不变），12 张小桌合并为每房一张边柜，
  卧室补书桌椅/床头灯/地毯，走廊加鞋柜+长毯，客厅加电视柜/落地灯/绿植/挂画。
- 2026-10-14：审计复核：静态几何 AABB 穿模仅剩 20 处墙角相交（建筑正常），
  家具间零穿模；9 个房间视图截图确认无悬空、无穿模。
- 2026-10-14：回归验证：home_chores / global_navigation / home_tour / two_hand_sweep /
  tool_contact_gate / online_planning / position_queries 全部 PASS，evidence JSON 已刷新；
  2 个失败项经基线 662f9e3 对照确认为预存问题，与本任务无关。
