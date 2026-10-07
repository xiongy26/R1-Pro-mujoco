#!/usr/bin/env python3
"""入口 1：无头仿真 + 离屏渲染 + 日志/取证（方案 F5 / 5.1）。

用法：
  python3 run_demo.py --headless                 # 完整任务（默认 --mode task）
  python3 run_demo.py --mode settle --steps 1500 # T2 静置测试（只复位不控制）
  python3 run_demo.py --mode goto --stage REACH  # R8 单阶段示教验证
产物：evidence/run_log.jsonl、evidence/result.json、evidence/frame_*.png
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent  # 本文件位于工作区根
sys.path.insert(0, str(PROJECT_ROOT))

from r1pro_demo.render import import_mujoco_with_fallback, is_blank, render_frame  # noqa: E402

mujoco = import_mujoco_with_fallback()  # noqa: E402

from r1pro_demo.build_model import NamedModel, build  # noqa: E402
from r1pro_demo.run_logger import RunLogger  # noqa: E402
from r1pro_demo.statemachine import SceneLayout, TaskStateMachine, State  # noqa: E402
from r1pro_demo import waypoints as W  # noqa: E402

CAMS = ["cam_top", "cam_front", "cam_side"]
TICK_EVERY = 25          # 步：tick 日志频率（方案 5.2）
RENDER_EVERY = 500       # 步：常规取证帧（轮换相机），阶段切换另有补帧
FRAME_SIZE = (640, 480)


def _save_stage_frames(model, data, out_dir: Path, counter: dict, tag: str) -> None:
    """阶段切换补帧：3 相机各 1 帧。"""
    for cam in CAMS:
        counter["n"] += 1
        path = out_dir / f"frame_{counter['n']:04d}_{tag}_{cam}.png"
        pixels = render_frame(model, data, cam, path, FRAME_SIZE)
        if is_blank(pixels):
            print(f"[render] warning: blank frame {path.name}")


def run_task(out_dir: Path, render_on: bool) -> int:
    model = build(PROJECT_ROOT / "models" / "home_scene.xml")
    named = NamedModel(model)
    data = mujoco.MjData(model)
    layout = SceneLayout(model, named)
    logger = RunLogger(out_dir)
    sm = TaskStateMachine(model, named, layout, logger)

    out_dir.mkdir(parents=True, exist_ok=True)
    # Q4 取证纪律：每次官方运行先清理上一轮的帧文件，避免多轮产物混淆编号
    for old in out_dir.glob("frame_*.png"):
        old.unlink()
    frame_counter = {"n": 0}
    last_state: State | None = None
    step_count = 0
    tick = 0
    t0 = time.perf_counter()

    while sm.state not in (State.DONE, State.FAILED):
        sm.step(data, data.time)

        # 阶段切换补帧（INIT enter 之后开始有状态，切换点各出 3 帧）
        if last_state is not None and sm.state != last_state and render_on:
            _save_stage_frames(model, data, out_dir, frame_counter,
                               f"{last_state.value.lower()}2{sm.state.value.lower()}")
        last_state = sm.state

        mujoco.mj_step(model, data)
        step_count += 1

        if step_count % TICK_EVERY == 0:
            tick = sm.make_tick_record(data, data.time)
            logger.log(tick)
        if render_on and step_count % RENDER_EVERY == 0:
            cam = CAMS[(step_count // RENDER_EVERY) % len(CAMS)]
            frame_counter["n"] += 1
            render_frame(model, data, cam,
                         out_dir / f"frame_{frame_counter['n']:04d}_t{data.time:06.2f}_{cam}.png",
                         FRAME_SIZE)

    # 收尾：终态补帧 + 结算
    if render_on:
        _save_stage_frames(model, data, out_dir, frame_counter, f"final_{sm.state.value.lower()}")
        tick = sm.make_tick_record(data, data.time)
        logger.log(tick)

    result = sm.result(sim_time=data.time, frames=frame_counter["n"])
    logger.finish(result)

    ok = result["success"]
    print("=" * 60)
    print(f"[run_demo] 状态: {sm.state.value}  success={ok}")
    print(f"[run_demo] 模拟时长 {result['sim_time_s']}s / 墙钟 {result.get('wall_time_s')}s / 帧 {result['frames']}")
    if result["failure_reason"]:
        print(f"[run_demo] 失败原因: {result['failure_reason']}")
    print(f"[run_demo] checks: {result['checks']}")
    print(f"[run_demo] 杯子最终位 {result['final_mug5_pos']} -> 目标 {result['target_pos']}")
    print(f"[run_demo] 产物: {out_dir / 'result.json'}")
    return 0 if ok else 1


def run_settle(out_dir: Path, steps: int) -> int:
    """T2 判据 3：只复位不控制，验证静置稳定性。"""
    model = build(PROJECT_ROOT / "models" / "home_scene.xml")
    named = NamedModel(model)
    data = mujoco.MjData(model)
    layout = SceneLayout(model, named)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)

    import numpy as np

    for _ in range(steps):
        mujoco.mj_step(model, data)

    print(f"[settle] {steps} 步（{data.time:.2f}s）后：")
    ok = True
    for name, bid in (("mug_5", layout.mug5_body), ("mug_6", named.body_id("body_obj_mug_6"))):
        pos = data.xpos[bid]
        jid = int(model.body_jntadr[bid])  # freejoint 无名，经 body 反查
        qadr = int(model.jnt_qposadr[jid])
        dadr = int(model.jnt_dofadr[jid])
        vel = float(np.linalg.norm(data.qvel[dadr:dadr + 3]))
        bottom_z = float(data.site_xpos[named.site_id(f"bottom_site_{name}")][2])
        on_table = abs(bottom_z - W.TABLETOP_Z) < 0.02
        good = vel < 0.01 and on_table
        ok = ok and good
        print(f"  {name}: pos=[{pos[0]:+.4f} {pos[1]:+.4f} {pos[2]:+.4f}] "
              f"|v|={vel:.5f} m/s bottom_z={bottom_z:.4f} {'ok' if good else '<-- FAIL'}")
    # 机器人关节未发散（全部在限位内）
    n_bad = 0
    for j in range(model.njnt):
        if model.jnt_limited[j]:
            q = data.qpos[model.jnt_qposadr[j]]
            lo, hi = model.jnt_range[j]
            if not (lo - 0.05 <= q <= hi + 0.05):
                name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j)
                print(f"  joint {name} 超限: {q:.3f} not in [{lo:.3f},{hi:.3f}] <-- FAIL")
                n_bad += 1
    ok = ok and n_bad == 0
    warn = sum(int(data.warning[i].number) for i in range(len(data.warning)))
    ok = ok and warn == 0
    print(f"  机器人: 超限关节数={n_bad} 物理警告={warn} {'ok' if ok else '<-- FAIL'}")
    print(f"[settle] 结果: {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


def run_goto(out_dir: Path, stage: str) -> int:
    """R8：单阶段验证——直接向指定关键帧插值并渲染（示教辅助）。"""
    model = build(PROJECT_ROOT / "models" / "home_scene.xml")
    named = NamedModel(model)
    data = mujoco.MjData(model)
    layout = SceneLayout(model, named)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)

    from r1pro_demo.controller import JointWaypointExecutor

    target_map = {
        "PREGRASP": {**W.ARM_PREGRASP, **W.GRIPPER_OPEN},
        "LIFT": {**W.ARM_LIFT},
        "PLACE_ABOVE": {**W.ARM_PLACE_ABOVE},
        "PLACE_DOWN": {**W.ARM_PLACE_DOWN},
    }
    if stage not in target_map:
        print(f"[goto] 未知阶段 {stage}，可选：{list(target_map)}")
        return 2
    executor = JointWaypointExecutor(model, named, 2.5)
    executor.start(data, target_map[stage])

    # Q4：goto 是调试工具，输出进 selftest 目录，不混官方取证
    out_dir = out_dir / "selftest"
    out_dir.mkdir(parents=True, exist_ok=True)
    frame_counter = {"n": 0}
    step_count = 0
    done = False
    while data.time < 6.0:
        if not done and executor.step(data):
            done = True
            errs = executor.joint_errors(data)
            print(f"[goto] {stage} 插值完成，最大关节误差 {max(errs.values()):.4f} rad")
            print(f"[goto] grasp_site = [{', '.join(f'{v:+.4f}' for v in data.site_xpos[layout.grasp_site])}]")
        mujoco.mj_step(model, data)
        step_count += 1
        if step_count % 500 == 0:
            frame_counter["n"] += 1
            render_frame(model, data, "cam_front",
                         out_dir / f"goto_{stage}_{frame_counter['n']:02d}.png", FRAME_SIZE)
    print(f"[goto] 结束 grasp_site={data.site_xpos[layout.grasp_site].round(4).tolist()} "
          f"杯位={data.xpos[layout.mug5_body].round(4).tolist()}")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="无头取证模式（等价 --mode task）")
    parser.add_argument("--mode", choices=["task", "settle", "goto"], default="task")
    parser.add_argument("--out", default=str(PROJECT_ROOT / "evidence"))
    parser.add_argument("--steps", type=int, default=1500, help="settle 模式步数")
    parser.add_argument("--stage", default="PREGRASP", help="goto 模式目标阶段")
    parser.add_argument("--render", choices=["on", "off"], default="on",
                        help="渲染开关（off 时仅出日志与 result.json，R5 兜底）")
    args = parser.parse_args()

    out_dir = Path(args.out)
    if args.headless and args.mode == "task":
        args.mode = "task"
    if args.mode == "task":
        return run_task(out_dir, render_on=args.render == "on")
    if args.mode == "settle":
        return run_settle(out_dir, args.steps)
    return run_goto(out_dir, args.stage)


if __name__ == "__main__":
    raise SystemExit(main())
