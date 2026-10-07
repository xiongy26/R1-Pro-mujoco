"""关节空间插值执行器与底座限速轨迹（方案 5.1 契约）。

- JointWaypointExecutor：五次多项式时间缩放 s(τ)=10τ³-15τ⁴+6τ⁵，从当前关节角
  平滑插值到目标关键帧，逐步写入对应位置伺服 ctrl。
- BaseMover：底座 3 执行器的路径点跟踪，直线段 + 五次多项式过渡，
  线速度/角速度限幅（方案 4.3：0.15 m/s / 0.4 rad/s）。
"""

from __future__ import annotations

import math

import mujoco
import numpy as np

from .build_model import NamedModel

BASE_JOINTS = ("base_slide_x", "base_slide_y", "base_hinge_z")


def quintic(tau: float) -> float:
    """归一化时间 [0,1] -> 平滑缩放 [0,1]（零速度/零加速度端点）。"""
    tau = min(max(tau, 0.0), 1.0)
    return tau * tau * tau * (10.0 - 15.0 * tau + 6.0 * tau * tau)


class JointWaypointExecutor:
    """从当前关节角到目标关键帧的五次多项式插值，写 act_<joint> 伺服。"""

    def __init__(self, model: mujoco.MjModel, named: NamedModel, duration_s: float) -> None:
        if duration_s <= 0:
            raise ValueError("duration_s must be positive")
        self.model = model
        self.named = named
        self.duration = duration_s
        self._t = 0.0
        self._active = False
        self._q0: dict[str, float] = {}
        self._q1: dict[str, float] = {}
        self._act_ids: dict[str, int] = {}

    def start(self, data: mujoco.MjData, targets: dict[str, float]) -> None:
        """记录起点并启动一次插值。targets 只含要动的关节。"""
        self._q0 = {}
        self._q1 = dict(targets)
        self._act_ids = {}
        for jname, target in targets.items():
            qadr = self.named.joint_qpos_adr(jname)
            self._q0[jname] = float(data.qpos[qadr])
            self._act_ids[jname] = self.named.actuator_for_joint(jname)
        self._t = 0.0
        self._active = True

    def step(self, data: mujoco.MjData) -> bool:
        """每仿真步调用：写 ctrl；返回插值是否完成。"""
        if not self._active:
            return True
        self._t += self.model.opt.timestep
        tau = self._t / self.duration
        s = quintic(tau)
        for jname, q_start in self._q0.items():
            target = q_start + (self._q1[jname] - q_start) * s
            data.ctrl[self._act_ids[jname]] = target
        if tau >= 1.0:
            self._active = False
            return True
        return False

    def joint_errors(self, data: mujoco.MjData) -> dict[str, float]:
        """各目标关节当前误差（诊断用；S2 后完成判据改用速度+site 门）。"""
        return {
            jname: abs(float(data.qpos[self.named.joint_qpos_adr(jname)]) - target)
            for jname, target in self._q1.items()
        }

    def max_joint_speed(self, data: mujoco.MjData) -> float:
        """目标关节的最大角速度（S2 完成判据：插值结束后速度收敛）。"""
        speed = 0.0
        for jname in self._q1:
            dadr = self.named.joint_dof_adr(jname)
            speed = max(speed, abs(float(data.qvel[dadr])))
        return speed


class BaseMover:
    """底座 (x, y, yaw) 路径点跟踪：五次多项式过渡 + 限速定时长。"""

    def __init__(self, model: mujoco.MjModel, named: NamedModel,
                 vmax: float = 0.15, wmax: float = 0.4) -> None:
        self.model = model
        self.named = named
        self.vmax = vmax
        self.wmax = wmax
        self._act_ids = [named.actuator_for_joint(j) for j in BASE_JOINTS]
        self._t = 0.0
        self._duration = 0.0
        self._p0 = np.zeros(3)
        self._p1 = np.zeros(3)
        self.target = self._p1.copy()
        self._active = False

    @staticmethod
    def _base_pose(data: mujoco.MjData, named: NamedModel) -> np.ndarray:
        return np.array([data.qpos[named.joint_qpos_adr(j)] for j in BASE_JOINTS])

    def move_to(self, data: mujoco.MjData, x: float, y: float, yaw: float,
                vmax: float | None = None, wmax: float | None = None) -> None:
        """设定下一段轨迹（由状态机按段调用）。限速决定段时长。"""
        vmax = self.vmax if vmax is None else vmax
        wmax = self.wmax if wmax is None else wmax
        self._p0 = self._base_pose(data, self.named)
        self._p1 = np.array([x, y, yaw])
        self.target = self._p1.copy()  # 段终点命令位姿（N5 到位门判据用）
        dxy = float(np.linalg.norm(self._p1[:2] - self._p0[:2]))
        dyaw = abs(self._wrap_pi(self._p1[2] - self._p0[2]))
        t_lin = dxy / vmax if vmax > 0 else 0.0
        t_ang = dyaw / wmax if wmax > 0 else 0.0
        self._duration = max(t_lin, t_ang, 0.5)  # 最短 0.5s 防速度冲击
        self._t = 0.0
        self._active = True

    def base_error(self, data: mujoco.MjData) -> tuple[float, float, float]:
        """当前底座位姿相对段终点命令的误差 (|dx|, |dy|, |dyaw|)——
        N5：PD 跟随滞后约 0.10m，到位判据必须对物理 qpos 而非命令。"""
        pose = self._base_pose(data, self.named)
        return (
            abs(float(pose[0] - self.target[0])),
            abs(float(pose[1] - self.target[1])),
            abs(self._wrap_pi(float(pose[2] - self.target[2]))),
        )

    def step(self, data: mujoco.MjData) -> bool:
        if not self._active:
            return True
        self._t += self.model.opt.timestep
        tau = self._t / self._duration
        s = quintic(tau)
        delta = self._p1 - self._p0
        delta[2] = self._wrap_pi(delta[2])  # yaw 走最短角
        pose = self._p0 + delta * s
        for i, act_id in enumerate(self._act_ids):
            data.ctrl[act_id] = pose[i]
        if tau >= 1.0:
            self._active = False
            return True
        return False

    @staticmethod
    def _wrap_pi(angle: float) -> float:
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle
