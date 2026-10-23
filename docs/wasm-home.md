# R1 Pro 居家家务仿真

```bash
python3 serve_web.py --port 8097
```

打开 <http://127.0.0.1:8097/web/>。无需安装 npm 依赖或构建，物理引擎与资源随项目保存。
默认绑定本机回环地址，静态服务只提供 `web/` 与 `assets/`。

## 场景与家务

场景是一间有生活痕迹的住宅，包含客厅、餐区、厨房、两间卫浴、两间卧室、书房和
生活阳台。物品尺寸按米建模，机器人沿家具前方通道行动，物理模型保留正确的 URDF
固定连杆层级。

- **逐室整理**：进入厨房、两卫、两卧和书房，夹起散放的杯子，搬到真实家具上的收纳托盘并放稳。
- **整理凌乱桌面**：把散放的咖啡杯、水瓶和积木逐一拿起，检查置物架；缺少时先打印、冷却、取件并安装，再移到打印出的双层架，放稳后松手。
- **收拾沙发杂物**：绕过茶几，弯腰抓取坐垫上的毛绒玩具、遥控器和口袋书，抬高以避开篮沿，搬入边几上的收纳篮。
- **完成整套家务**：连续整理桌面和沙发，保留中间的整理结果；另有八区巡回与全屋导航。

开始任务会切到相应的近景，便于看清物品。随时可切换全屋、桌面、沙发、打印机
视角，拖动旋转或滚轮缩放；空格暂停/继续。“恢复凌乱”恢复所有道具的初始状态。

## 物理与演示边界

官方 MuJoCo 3.13.0 WASM 负责 2 ms 物理步，Three.js r180 渲染编译网格和
`geom_xpos / geom_xmat`。模型为 `nq=116 / nv=103 / nu=25`，包含机器人 25 个
自由度、12 件家务物品与 1 个打印置物架的自由刚体。

桌面和沙发物品没有附着约束，靠指腹接触、摩擦及位置伺服搬运。实时观测生成笛卡尔目标，运行时数值 IK 与接触力反馈控制抓取和搬运；缓存姿态只作为求解种子。物品位姿只在初始化/
恢复凌乱时由引擎重置，执行任务期间不直接写物品 qpos，不使用消失动画代表整理。

家具使用刚体碰撞；布料、毯子与窗帘是视觉软装，不是柔性物理。玩具、杯子等使用
简化碰撞体，杯子为小杯，书本为口袋书。底座保留平面位置伺服，导航改为在线障碍地图和 A* 重规划；不模拟轮胎驱动，也没有相机识别或通用抓取。默认观测直接来自当前仿真几何与物品位姿，外部观测可通过接口接入，详见 [在线规划说明](online-planning.md)。不能作为实机或随机布局下的成功率证据。抓持、抬升或收纳位置不满足判据时，任务会明确停止。

## 大型 3D 打印机

“打印并取出置物架”可单独体验完整制造和搬运流程；桌面整理及整套家务会自动
检查“已有合适置物架”选项，缺少时打印，已有时跳过。这个选项代表场景库存输入，
不代表相机识别。生成的架子约 40 × 60 cm，放到新增收纳台，三件桌面杂物收纳在上层。
打印机采用封闭工业机柜，带透明铰链门、观察窗、XY 导轨/皮带、Z 轴丝杆、
热床调平机构、打印头散热片/风扇、卷绕线轴、送丝管、拖链、通风口和动态控制屏。
XY 横梁、打印头和拖链联动；冷却完成后开门，再抓取打印件。
这些机械细节和门是可视化模型，碰撞由简化机柜、热床及支撑体提供。
取件搬运在线规划避障路径和末端目标，并检查打印件实际安装位姿。新增专用视角和状态/进度显示。

打印和冷却是分别 16 秒、3 秒的加速模拟，不连接硬件。打印阶段打印件不参与碰撞，
固定在热床并逐层显露；冷却后释放自由刚体，此后不再写入打印件位置，不使用握持约束。
必须经过双侧接触、至少 5 cm 抬升和 1 秒握持、安装位置误差小于 5 cm、姿态与速度检查。

```bash
node scripts/test_web_sim.mjs print
python3 scripts/check_printer_browser.py
```

## 重建

需要 Python `mujoco / numpy / scipy`（见 `requirements.txt`）：

```bash
python3 scripts/export_robot_xml.py
python3 scripts/check_robot_alignment.py
python3 scripts/build_web_scene.py
```

生成器从修复后的机器人资产组装场景，输出 `web/model/home.xml`、VFS 资源清单
`assets.json` 与 `poses.json`。FK/IK 使用与 WASM 相同的场景和物品尺寸，所有机器人
网格继续引用原 `assets/r1_pro/meshes/`，没有第二份独立机器人。

## 验证与产物

```bash
node scripts/test_web_sim.mjs           # 默认完整连续家务
node scripts/test_web_sim.mjs print desk sofa home # 独立任务验证
python3 scripts/check_web_browser.py    # 启动服务后，Chrome + Playwright 浏览器验证
```

物理回归独立检查六件物品收纳位置与稳定速度、双侧接触力、有限状态、接触采样穿透
低于 5 mm、MuJoCo 零警告及重置。

打印独立验证产物在 `evidence/printer/`，包含 `printing.png`、`installed-shelf.png`、
`home-with-printer.png`、`open-door-takeout.png` 和打印/跳过/重置分支的 `browser-result.json`。

当前场景证据在 `evidence/web-sim/`。

| 文件 | 内容 |
| --- | --- |
| `physics-result.json` | WASM 物理结果、接触采样、最终位置及场景哈希 |
| `browser-result.json` | 连续家务、重置与页面错误检查 |
| `messy-home.png` / `clean-home.png` | 整理前后的全屋截图 |
| `table-carry.png` / `table-organized.png` | 桌面搬运和归纳 |
| `sofa-carry.png` / `sofa-organized.png` | 沙发杂物搬运和归纳 |
| `mobile.png` | 手机布局 |

## 代码

| 路径 | 责任 |
| --- | --- |
| `serve_web.py` | 静态服务与 WASM MIME |
| `web/src/simulation.js` | WASM 加载、任务、执行器、接触测量及失败检查 |
| `web/src/printer.js` | 工业打印机几何、材质、门/传动动画及动态屏幕 |
| `web/src/viewer.js` | 物理坐标驱动的渲染、软装与材质 |
| `web/src/main.js` | 页面操作和固定物理步进 |
| `scripts/build_web_scene.py` | 家具、道具、收纳区和 IK 轨迹 |

运行时来源、版本、哈希与许可证见 `web/vendor/PROVENANCE.md`；机器人许可仍保留在
`LICENSES/`。WASM 接触向量包装与力缓冲会显式释放，避免长任务堆内存累积。
