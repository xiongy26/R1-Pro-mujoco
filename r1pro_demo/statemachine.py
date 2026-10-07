"""演示任务状态机（方案 4.3 / 5.1）：导航→对准→抓取→搬运→放置 全流程。

任一阶段超时或判据失败 -> FAILED 结算（不重试，方案 2.2 失败重试口径）。
最终判定全部基于 mjData 物理量，独立复核见 scripts/check_evidence.py。
"""

from __future__ import annotations

import enum
import math

import mujoco
import numpy as np

from . import waypoints as W
from .build_model import NamedModel
from .controller import BaseMover, JointWaypointExecutor
from .run_logger import RunLogger


class State(enum.Enum):
    INIT = "INIT"
    NAVIGATE = "NAVIGATE"
    ALIGN = "ALIGN"
    REACH = "REACH"
    GRASP = "GRASP"
    LIFT = "LIFT"
    TRANSPORT = "TRANSPORT"
    PLACE = "PLACE"
    RETREAT = "RETREAT"
    DONE = "DONE"
    FAILED = "FAILED"


class SceneLayout:
    """从编译后的模型读取的场景锚点（命名契约见方案 5.3）。"""

    def __init__(self, model: mujoco.MjModel, named: NamedModel) -> None:
        self.named = named
        self.mug5_body = named.body_id("body_obj_mug_5")
        # 杯子的 freejoint 无名字，经 body_jntadr 反查
        self.mug5_joint = int(model.body_jntadr[self.mug5_body])
        self.mug5_qadr = int(model.jnt_qposadr[self.mug5_joint])
        self.mug5_dadr = int(model.jnt_dofadr[self.mug5_joint])
        self.mug5_bottom_site = named.site_id("bottom_site_mug_5")
        self.target_site = named.site_id("target_place_site")
        self.grasp_site = named.site_id("grasp_site")

        self.mug5_geoms = self._subtree_geoms(model, "body_obj_mug_5")
        self.finger_geoms = (
            self._subtree_geoms(model, "right_gripper_finger_link1")
            + self._subtree_geoms(model, "right_gripper_finger_link2")
        )
        # Q3：trim 拖杯检测用"臂前段"（腕 + 爪），钩挂只会发生在这里
        self.arm_front_geoms = (self._subtree_geoms(model, "right_arm_link6")
                                + self._subtree_geoms(model, "right_arm_link7"))
        if not self.mug5_geoms:
            raise ValueError("no collision geoms under body_obj_mug_5 subtree")
        self.tabletop_z = W.TABLETOP_Z
        # 目标点（世界系，从 site 静态定义读取）
        self.target_pos = (
            model.site_pos[self.target_site]
            + model.body_pos[model.site_bodyid[self.target_site]]
        ).copy()

    @staticmethod
    def _subtree_geoms(model: mujoco.MjModel, body_name: str) -> list[int]:
        """body 子树（含嵌套子 body）的全部 geom——杯体几何在子 body object_mug_5 上（P1）。"""
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body_name)
        if bid < 0:
            raise ValueError(f"body not found: {body_name}")
        subtree = {bid}
        frontier = [bid]
        while frontier:
            parent = frontier.pop()
            for child in range(model.nbody):
                if model.body_parentid[child] == parent and child not in subtree:
                    subtree.add(child)
                    frontier.append(child)
        return [g for g in range(model.ngeom) if model.geom_bodyid[g] in subtree]


class TaskStateMachine:
    """每个仿真步调用 step()；结算数据用 result() 获取。"""

    def __init__(self, model: mujoco.MjModel, named: NamedModel,
                 layout: SceneLayout, logger: RunLogger | None = None) -> None:
        self.model = model
        self.named = named
        self.layout = layout
        self.logger = logger
        self.state = State.INIT
        self.failure: str | None = None
        self.stage_timeline: list[dict] = []
        self.checks: dict = {}
        self.grasp_contact_ok: bool | None = None

        self.mover = BaseMover(model, named)
        self.arm_exec = JointWaypointExecutor(model, named, duration_s=1.0)
        self._t_enter = 0.0
        self._stable_steps = 0          # 底座到位稳定窗（各阶段独立复用）
        self._rest_steps = 0            # 结算静止计数
        self._place_phase = "above"     # PLACE 内部子阶段
        self._grasp_phase = "idle"      # GRASP 内部子阶段（N5 相位化）
        self._reach_phase = "idle"      # REACH 内部子阶段（Q1 两段式接近）
        self._trim_tries = 0
        self._confirm_t0 = 0.0
        self._grasp_ref: np.ndarray | None = None
        self._executor_done = False
        self.grasp_contact_z: tuple | None = None

    # ---------- 物理量读取 ----------
    def mug5_pos(self, data) -> np.ndarray:
        return data.qpos[self.layout.mug5_qadr:self.layout.mug5_qadr + 3].copy()

    def mug5_quat(self, data) -> np.ndarray:
        return data.qpos[self.layout.mug5_qadr + 3:self.layout.mug5_qadr + 7].copy()

    def mug5_linvel(self, data) -> np.ndarray:
        return data.qvel[self.layout.mug5_dadr:self.layout.mug5_dadr + 3].copy()

    def base_pose(self, data) -> np.ndarray:
        return np.array([data.qpos[self.named.joint_qpos_adr(j)]
                         for j in ("base_slide_x", "base_slide_y", "base_hinge_z")])

    def grip_opening(self, data) -> float:
        return float(sum(data.qpos[self.named.joint_qpos_adr(j)] for j in W._RFINGER))

    def upright_deg(self, data) -> float:
        zz = float(data.xmat[self.layout.mug5_body][8])  # R[2][2] = 杯轴与竖直夹角余弦
        return math.degrees(math.acos(max(-1.0, min(1.0, zz))))

    def mug5_finger_contact(self, data) -> tuple[float, float, float]:
        """杯-指接触：返回 (最大法向力, 接触点 z 最小, z 最大)；无接触时 z 为 NaN。
        接触 z 用于硬约束 b 核验：指面接触高度须落在杯身 0.75-0.86 带。"""
        mug = set(self.layout.mug5_geoms)
        fin = set(self.layout.finger_geoms)
        force = 0.0
        z_lo, z_hi = float("nan"), float("nan")
        f_vec = np.zeros(6)
        for i in range(data.ncon):
            con = data.contact[i]
            pair = {int(con.geom1), int(con.geom2)}
            if pair & mug and pair & fin and con.efc_address >= 0:
                mujoco.mj_contactForce(self.model, data, i, f_vec)
                force = max(force, abs(float(f_vec[0])))
                z = float(con.pos[2])
                z_lo = z if math.isnan(z_lo) else min(z_lo, z)
                z_hi = z if math.isnan(z_hi) else max(z_hi, z)
        return force, z_lo, z_hi

    # ---------- 日志 ----------
    def _log_event(self, t: float, event: str, note: str = "", data=None) -> None:
        if self.logger is None:
            return
        record = {"t": round(t, 4), "state": self.state.value, "event": event, "note": note}
        if data is not None:
            record["base"] = [round(v, 4) for v in self.base_pose(data)]
            record["mug5"] = [round(v, 4) for v in self.mug5_pos(data)]
        self.logger.log(record)

    def _switch(self, data, t: float, new_state: State, note: str = "") -> None:
        self._log_event(t, "exit", f"{self.state.value} -> {new_state.value}", data)
        self.stage_timeline.append({
            "state": self.state.value, "t_enter": round(self._t_enter, 4), "t_exit": round(t, 4),
        })
        self.state = new_state
        self._t_enter = t
        self._log_event(t, "enter", note, data)
        if new_state in (State.DONE, State.FAILED):
            # 终态不再发生状态切换，直接补记进时间线（A4 要求全阶段可追溯）
            self.stage_timeline.append({
                "state": new_state.value, "t_enter": round(t, 4), "t_exit": round(t, 4),
            })

    def _fail(self, data, t: float, reason: str) -> None:
        self.failure = reason
        self._switch(data, t, State.FAILED, reason)

    # ---------- 主步进 ----------
    def step(self, data, t: float) -> tuple[State, dict | None]:
        if self.state in (State.DONE, State.FAILED):
            return self.state, None
        if t > W.TOTAL_TIMEOUT:
            self._fail(data, t, f"total timeout {W.TOTAL_TIMEOUT}s")
            return self.state, None
        handler = getattr(self, f"_do_{self.state.value.lower()}")
        timeout = W.STAGE_TIMEOUT.get(self.state.value)
        if timeout is not None and t - self._t_enter > timeout:
            self._fail(data, t, f"stage {self.state.value} timeout ({timeout}s)")
            return self.state, None
        handler(data, t)
        return self.state, None

    # ---------- 底座闭环补偿（site 与底座刚体固连：base -= site 残差） ----------
    def _arm_cup_in_contact(self, data) -> bool:
        """Q3：爪/腕前段与杯之间的任何活跃接触（trim 前置硬检查——有接触
        说明臂已钩挂杯体，此时平移底座只会拖杯，必须 FAILED 而非追赶）。"""
        mug = set(self.layout.mug5_geoms)
        arm = set(self.layout.finger_geoms) | set(self.layout.arm_front_geoms)
        for i in range(data.ncon):
            con = data.contact[i]
            pair = {int(con.geom1), int(con.geom2)}
            if pair & mug and pair & arm and con.efc_address >= 0:
                return True
        return False

    def _issue_trim(self, data, t: float, target_xy, yaw_target: float, note: str) -> bool:
        """发出一次底座补偿（yaw 一律回名义航向，N5：消除 trim 累积漂移）。
        前置硬检查：臂/爪与杯已接触时拒绝平移（Q3，决不拖杯）。
        返回是否存在需要补偿的残差。"""
        if self._arm_cup_in_contact(data):
            self._fail(data, t, f"{note} aborted: arm/cup in contact, refusing to drag cup")
            self._grasp_phase = "aborted"
            self._place_phase = "aborted"
            return False
        site = data.site_xpos[self.layout.grasp_site]
        dx = float(site[0] - target_xy[0])
        dy = float(site[1] - target_xy[1])
        dist = math.hypot(dx, dy)
        self._trim_tries += 1
        if dist <= W.BASE_TRIM_TRIGGER:
            return False
        scale = min(1.0, W.BASE_TRIM_MAX / dist)
        pose = self.base_pose(data)
        self.mover.move_to(data, pose[0] - dx * scale, pose[1] - dy * scale, yaw_target)
        self._log_event(t, "tick",
                        f"{note}#{self._trim_tries}: site-目标残差 ({dx:+.3f},{dy:+.3f}) m，"
                        f"yaw->{yaw_target:.3f}", data)
        return True

    def _wait_base_settled(self, data, tol_xy: float | None = None) -> bool:
        """N5：底座 PD 滞后约 0.10m——对物理 qpos 判到位（连续 BASE_SETTLE_STEPS 步）。
        tol_xy：到位门；trim 段用更严的 BASE_TRIM_TOL（残差闭环精度），默认导航口径。"""
        tol = W.BASE_TOL_XY if tol_xy is None else tol_xy
        self.mover.step(data)
        ex, ey, eyaw = self.mover.base_error(data)
        if (ex <= tol and ey <= tol and eyaw <= W.BASE_TOL_YAW):
            self._stable_steps += 1
        else:
            self._stable_steps = 0
        return self._stable_steps >= W.BASE_SETTLE_STEPS

    # ---------- 各阶段 ----------
    def _do_init(self, data, t: float) -> None:
        if not getattr(self, "_init_done", False):
            mujoco.mj_resetDataKeyframe(self.model, data, 0)
            mujoco.mj_forward(self.model, data)
            self._init_done = True
            self._log_event(t, "enter", "reset to home keyframe", data)
        if t - self._t_enter >= 0.5:
            self._switch(data, t, State.NAVIGATE, "scene settled")

    def _do_navigate(self, data, t: float) -> None:
        if not self.mover._active and self._stable_steps == 0:
            x, y, yaw = W.BASE_NAV
            self.mover.move_to(data, x, y, yaw)
        self.mover.step(data)
        self._advance_if_base_settled(data, t, State.ALIGN, "aligned to pregrasp approach")

    def _do_align(self, data, t: float) -> None:
        if not self.mover._active and self._stable_steps == 0:
            x, y, yaw = W.BASE_PREGRASP
            self.mover.move_to(data, x, y, yaw)
        self.mover.step(data)
        self._advance_if_base_settled(data, t, State.REACH, "base at pregrasp")

    def _advance_if_base_settled(self, data, t: float, next_state: State, note: str) -> None:
        x, y, yaw = W.BASE_NAV if self.state == State.NAVIGATE else W.BASE_PREGRASP
        pose = self.base_pose(data)
        err_xy = math.hypot(pose[0] - x, pose[1] - y)
        err_yaw = abs((pose[2] - yaw + math.pi) % (2 * math.pi) - math.pi)
        if err_xy <= W.BASE_TOL_XY and err_yaw <= W.BASE_TOL_YAW:
            self._stable_steps += 1
        else:
            self._stable_steps = 0
        if self._stable_steps >= W.BASE_SETTLE_STEPS:
            self._stable_steps = 0
            self._switch(data, t, next_state, f"{note} (err_xy={err_xy:.4f}, err_yaw={err_yaw:.4f})")

    def _do_reach(self, data, t: float) -> None:
        """Q1/R5：三段式接近——lift（原地抬臂，远离杯零风险）->
        traverse（高位横移到杯口上方）-> descend（垂直下探），
        全程持续重发底座命令（Q2 hold），完成门合取世界系底座位姿（Q2）。"""
        if self._reach_phase == "idle":
            self._reach_phase = "lift"
            self.arm_exec = JointWaypointExecutor(self.model, self.named,
                                                  W.STAGE_DURATION["REACH_LIFT"])
            # 抬臂途中张开夹爪（下探时开口 96.9mm 包住杯身，不张开必撞）
            self.arm_exec.start(data, {**W.ARM_LIFT_PREP, **W.GRIPPER_OPEN})
            self._executor_done = False
            self._log_event(t, "tick", "reach lift: raise arm away from cup", data)
        self._hold_base(data)
        if self._reach_phase == "lift":
            if not self._executor_done and self.arm_exec.step(data):
                self._executor_done = True
            if self._executor_done and self.arm_exec.max_joint_speed(data) < W.ARM_SETTLE_VEL:
                self._reach_phase = "swing"
                self.arm_exec = JointWaypointExecutor(self.model, self.named,
                                                      W.STAGE_DURATION["REACH_TRAVERSE"])
                self.arm_exec.start(data, W.ARM_SWING)
                self._executor_done = False
                self._log_event(t, "tick", "reach traverse: high arc to hover above cup", data)
        if self._reach_phase == "swing":
            if not self._executor_done and self.arm_exec.step(data):
                self._executor_done = True
            if self._executor_done and self.arm_exec.max_joint_speed(data) < W.ARM_SETTLE_VEL:
                site = data.site_xpos[self.layout.grasp_site]
                cup = self.mug5_pos(data)
                xy_res = math.hypot(site[0] - cup[0], site[1] - cup[1])
                if xy_res > W.SWING_XY_TOL:
                    self._fail(data, t, f"swing gate: site-杯心 xy {xy_res * 100:.1f}cm "
                                        f"> {W.SWING_XY_TOL * 100:.0f}cm")
                    self._reach_phase = "aborted"
                    return
                if site[2] < W.SWING_MIN_Z:
                    self._fail(data, t, f"swing gate: site z {site[2]:.3f} < {W.SWING_MIN_Z}")
                    self._reach_phase = "aborted"
                    return
                self._reach_phase = "descend"
                self.arm_exec = JointWaypointExecutor(self.model, self.named,
                                                      W.STAGE_DURATION["REACH_DESCEND"])
                self.arm_exec.start(data, W.ARM_PREGRASP)
                self._executor_done = False
                self._log_event(t, "tick",
                                f"reach descend: hover site=[{site[0]:+.3f},{site[1]:+.3f},{site[2]:+.3f}]",
                                data)
        elif self._reach_phase == "descend":
            if not self._executor_done and self.arm_exec.step(data):
                self._executor_done = True
            if self._executor_done and self.arm_exec.max_joint_speed(data) < W.ARM_SETTLE_VEL:
                # Q2：世界系底座门（底座系相对量对漂移失明）
                pose = self.base_pose(data)
                base_err = math.hypot(pose[0] - W.BASE_PREGRASP[0], pose[1] - W.BASE_PREGRASP[1])
                yaw_err = abs((pose[2] - W.BASE_PREGRASP[2] + math.pi) % (2 * math.pi) - math.pi)
                if base_err > W.BASE_TOL_XY or yaw_err > W.BASE_TOL_YAW:
                    self._fail(data, t,
                               f"reach base drift gate: base=[{pose[0]:+.3f},{pose[1]:+.3f}] "
                               f"err {base_err * 100:.1f}cm / yaw {yaw_err:.3f}")
                    self._reach_phase = "aborted"
                    return
                # FK site 门（S2）
                site = data.site_xpos[self.layout.grasp_site]
                err = math.sqrt(
                    (site[0] - pose[0] - W.REACH_SITE_OFFSET[0]) ** 2
                    + (site[1] - pose[1] - W.REACH_SITE_OFFSET[1]) ** 2
                    + (site[2] - W.REACH_SITE_OFFSET[2]) ** 2)
                if err > W.REACH_SITE_TOL:
                    self._fail(data, t,
                               f"reach site gate: site=[{site[0]:+.3f},{site[1]:+.3f},{site[2]:+.3f}] "
                               f"偏离 FK 预期 {err * 100:.1f}cm (> {W.REACH_SITE_TOL * 100:.0f}cm)")
                    self._reach_phase = "aborted"
                    return
                self._reach_phase = "idle"
                self._switch(data, t, State.GRASP,
                             f"reach settled, site=[{site[0]:+.3f},{site[1]:+.3f},{site[2]:+.3f}] "
                             f"(FK 门 {err * 100:.1f}cm, 底座门 {base_err * 100:.1f}cm)")

    def _hold_base(self, data) -> None:
        """Q2/R5：臂运动阶段持续重发底座命令位姿（y 加前馈补偿），抑制臂摆
        反作用稳态漂移。门判据仍对名义 BASE_PREGRASP/BASE_PLACE。"""
        pose = W.BASE_PREGRASP if self.state in (State.REACH, State.GRASP) else W.BASE_PLACE
        vals = (pose[0], pose[1] + W.BASE_HOLD_Y_FEEDFORWARD, pose[2])
        for name, val in zip(("base_slide_x", "base_slide_y", "base_hinge_z"), vals):
            data.ctrl[self.named.actuator_for_joint(name)] = val

    def _do_grasp(self, data, t: float) -> None:
        # 相位：trim（发补偿）-> wait_base（物理到位门）-> close（闭合）-> confirm（抓持确认）
        if self._grasp_phase == "idle":
            self._grasp_ref = self.mug5_pos(data) - data.site_xpos[self.layout.grasp_site]
            self._trim_tries = 0
            self._stable_steps = 0
            self._grasp_phase = "trim"
        phase = self._grasp_phase
        if phase == "trim":
            need = self._issue_trim(data, t, self.mug5_pos(data)[:2],
                                    W.BASE_PREGRASP[2], "grasp trim")
            if not need:
                self._start_close(data)
            else:
                self._grasp_phase = "wait_base"
        elif phase == "wait_base":
            if self._wait_base_settled(data, W.BASE_TRIM_TOL):
                self._stable_steps = 0
                cup_xy = self.mug5_pos(data)[:2]
                site = data.site_xpos[self.layout.grasp_site]
                res = math.hypot(site[0] - cup_xy[0], site[1] - cup_xy[1])
                if res <= W.BASE_TRIM_RES_TOL:
                    self._start_close(data)   # N4 硬约束 a：残差 <=2cm 才允许水平接近
                elif self._trim_tries < W.BASE_TRIM_MAX_TRIES:
                    self._grasp_phase = "trim"
                else:
                    self._fail(data, t,
                               f"grasp trim residual {res * 1000:.0f}mm > "
                               f"{W.BASE_TRIM_RES_TOL * 1000:.0f}mm after {self._trim_tries} tries")
        elif phase == "close":
            self._hold_base(data)
            if self.arm_exec.step(data):
                self._grasp_phase = "confirm"
                self._confirm_t0 = t
                self._log_event(t, "tick", "gripper closed, holding", data)
        elif phase == "confirm":
            self._hold_base(data)
            if t - self._confirm_t0 >= W.GRASP_SETTLE_S:
                contact, z_lo, z_hi = self.mug5_finger_contact(data)
                slip = float(np.linalg.norm(
                    self.mug5_pos(data) - data.site_xpos[self.layout.grasp_site] - self._grasp_ref))
                self.grasp_contact_ok = contact > 0.0 and slip < W.CUP_SLIP_TOL
                self.grasp_contact_z = (z_lo, z_hi)
                self._grasp_phase = "idle"
                note = (f"contact={contact:.2f}N slip={slip * 1000:.1f}mm "
                        f"z=[{z_lo:.3f},{z_hi:.3f}] ok={self.grasp_contact_ok}")
                if self.grasp_contact_ok:
                    self._switch(data, t, State.LIFT, note)
                else:
                    self._fail(data, t, f"grasp confirm failed: {note}")

    def _start_close(self, data) -> None:
        self.arm_exec = JointWaypointExecutor(self.model, self.named, 0.4)
        self.arm_exec.start(data, W.GRIPPER_CLOSED)
        self._grasp_phase = "close"

    def _do_lift(self, data, t: float) -> None:
        if not getattr(self, "_lift_started", False):
            self.arm_exec = JointWaypointExecutor(self.model, self.named, W.STAGE_DURATION["LIFT"])
            self.arm_exec.start(data, W.ARM_LIFT)
            self._lift_started = True
            self._executor_done = False
        if not self._executor_done and self.arm_exec.step(data):
            self._executor_done = True
        if self._executor_done and self.arm_exec.max_joint_speed(data) < W.ARM_SETTLE_VEL:
            self._lift_started = False
            self._switch(data, t, State.TRANSPORT, "lifted")

    def _do_transport(self, data, t: float) -> None:
        if not self.mover._active and self._stable_steps == 0:
            x, y, yaw = W.BASE_PLACE
            self.mover.move_to(data, x, y, yaw)
        self.mover.step(data)
        # 底座到位（臂 ctrl 保持 LIFT 值随动）
        pose = self.base_pose(data)
        x, y, _ = W.BASE_PLACE
        if math.hypot(pose[0] - x, pose[1] - y) <= W.BASE_TOL_XY:
            self._stable_steps += 1
        else:
            self._stable_steps = 0
        if self._stable_steps >= W.BASE_SETTLE_STEPS:
            self._stable_steps = 0
            self._switch(data, t, State.PLACE, "arrived place side")

    def _do_place(self, data, t: float) -> None:
        phase = self._place_phase
        # Q2 同口径：臂运动阶段持续重发底座命令（活跃 trim 轨迹随后覆盖 hold）
        if phase in ("above", "down", "release"):
            self._hold_base(data)
        if phase == "above":
            if not getattr(self, "_above_started", False):
                self.arm_exec = JointWaypointExecutor(
                    self.model, self.named, W.STAGE_DURATION["PLACE_ABOVE"])
                self.arm_exec.start(data, W.ARM_PLACE_ABOVE)
                self._above_started = True
                self._executor_done = False
            if not self._executor_done and self.arm_exec.step(data):
                self._executor_done = True
            if (self._executor_done
                    and self.arm_exec.max_joint_speed(data) < W.ARM_SETTLE_VEL):
                self._above_started = False
                self._trim_tries = 0
                self._stable_steps = 0
                self._place_phase = "trim"
        elif phase == "trim":
            need = self._issue_trim(data, t, self.layout.target_pos[:2],
                                    W.BASE_PLACE[2], "place trim")
            self._place_phase = "wait_base" if need else "down"
        elif phase == "wait_base":
            if self._wait_base_settled(data, W.BASE_TRIM_TOL):
                self._stable_steps = 0
                site = data.site_xpos[self.layout.grasp_site]
                res = math.hypot(site[0] - self.layout.target_pos[0],
                                 site[1] - self.layout.target_pos[1])
                if res <= W.BASE_TRIM_RES_TOL:
                    self._place_phase = "down"
                elif self._trim_tries < W.BASE_TRIM_MAX_TRIES:
                    self._place_phase = "trim"
                else:
                    self._fail(data, t,
                               f"place trim residual {res * 1000:.0f}mm > "
                               f"{W.BASE_TRIM_RES_TOL * 1000:.0f}mm after {self._trim_tries} tries")
        elif phase == "down":
            if not getattr(self, "_down_started", False):
                self.arm_exec = JointWaypointExecutor(
                    self.model, self.named, W.STAGE_DURATION["PLACE_DOWN"])
                self.arm_exec.start(data, W.ARM_PLACE_DOWN)
                self._down_started = True
                self._executor_done = False
            if not self._executor_done and self.arm_exec.step(data):
                self._executor_done = True
            bottom_z = float(data.site_xpos[self.layout.mug5_bottom_site][2])
            cup_resting = bottom_z <= W.PLACE_REST_Z
            if self._executor_done and cup_resting:
                self._down_started = False
                self._place_phase = "release"
                self._log_event(t, "tick", f"cup bottom on table (z={bottom_z:.4f})", data)
        elif phase == "release":
            if not getattr(self, "_release_started", False):
                self.arm_exec = JointWaypointExecutor(
                    self.model, self.named, W.STAGE_DURATION["RELEASE"])
                self.arm_exec.start(data, W.GRIPPER_OPEN)
                self._release_started = True
                self._executor_done = False
                self._release_t0 = t
            if not self._executor_done and self.arm_exec.step(data):
                self._executor_done = True
            if self._executor_done and t - self._release_t0 > 0.5:
                self._release_started = False
                self._place_phase = "above"
                self._switch(data, t, State.RETREAT, "released")

    def _do_retreat(self, data, t: float) -> None:
        if not getattr(self, "_retreat_started", False):
            arm_home = {k: v for k, v in W.HOME_JOINTS.items()
                        if k.startswith("right_arm") or k.startswith("torso")}
            self.arm_exec = JointWaypointExecutor(self.model, self.named, W.STAGE_DURATION["RETREAT"])
            self.arm_exec.start(data, arm_home)
            self.mover.move_to(data, *W.BASE_RETREAT)
            self._retreat_started = True
            self._executor_done = False
        if not self._executor_done and self.arm_exec.step(data):
            self._executor_done = True
        mover_done = self.mover.step(data)
        vel = float(np.linalg.norm(self.mug5_linvel(data)))
        if vel < W.REST_VEL:
            self._rest_steps += 1
        else:
            self._rest_steps = 0
        if (self._executor_done and mover_done
                and self.arm_exec.max_joint_speed(data) < W.ARM_SETTLE_VEL
                and self._rest_steps >= W.REST_STEPS):
            self._retreat_started = False
            self._finalize(data, t)

    # ---------- 结算 ----------
    def _finalize(self, data, t: float) -> None:
        target = self.layout.target_pos
        cup = self.mug5_pos(data)
        pos_err = math.hypot(cup[0] - target[0], cup[1] - target[1])
        bottom_z = float(data.site_xpos[self.layout.mug5_bottom_site][2])
        rest_z_err = abs(bottom_z - self.layout.tabletop_z)
        upright = self.upright_deg(data)
        released = all(
            data.qpos[self.named.joint_qpos_adr(j)] >= W.GRIPPER_OPEN[j] - 0.005
            for j in W._RFINGER
        )
        no_err = all(int(data.warning[i].number) == 0 for i in range(len(data.warning)))
        vel_ok = self._rest_steps >= W.REST_STEPS
        self.checks = {
            "pos_err_m": round(pos_err, 4),
            "rest_z_err_m": round(rest_z_err, 4),
            "vel_ok": bool(vel_ok),
            "upright_deg": round(upright, 2),
            "gripper_released": bool(released),
            "grasp_contact_ok": self.grasp_contact_ok,
            "grasp_contact_z": (None if self.grasp_contact_z is None
                                else [round(float(v), 3) for v in self.grasp_contact_z]),
            "no_model_error": bool(no_err),
        }
        success = (
            pos_err <= W.POS_ERR_TOL
            and rest_z_err <= W.REST_Z_TOL
            and vel_ok
            and upright <= W.UPRIGHT_TOL_DEG
            and released
            and bool(self.grasp_contact_ok)
            and no_err
        )
        self._success = success
        self._switch(data, t, State.DONE if success else State.FAILED,
                     f"finalize: {self.checks}")

    def result(self, sim_time: float, frames: int) -> dict:
        """结算 result.json 内容（方案 5.2 契约）。"""
        success = bool(getattr(self, "_success", False)) and self.state == State.DONE
        data = self._last_data
        cup = self.mug5_pos(data) if data is not None else [0, 0, 0]
        return {
            "success": success,
            "failed_state": None if success else self.state.value,
            "failure_reason": self.failure,
            "stage_timeline": self.stage_timeline,
            "final_mug5_pos": [round(float(v), 4) for v in cup],
            "target_pos": [round(float(v), 4) for v in self.layout.target_pos],
            "checks": self.checks,
            "sim_time_s": round(sim_time, 3),
            "frames": frames,
            "settled_steps": self._rest_steps,
        }

    # tick 记录由 run_demo 每隔若干步调用
    def make_tick_record(self, data, t: float) -> dict:
        self._last_data = data
        cup = self.mug5_pos(data)
        return {
            "t": round(t, 4),
            "state": self.state.value,
            "event": "tick",
            "base": [round(float(v), 4) for v in self.base_pose(data)],
            "mug5": [round(float(v), 4) for v in cup],
            "mug5_quat": [round(float(v), 5) for v in self.mug5_quat(data)],
            "mug5_vel": [round(float(v), 4) for v in self.mug5_linvel(data)],
            "mug5_bottom_z": round(float(data.site_xpos[self.layout.mug5_bottom_site][2]), 4),
            "grasp_site": [round(float(v), 4) for v in data.site_xpos[self.layout.grasp_site]],
            "grip": round(self.grip_opening(data), 4),
        }
