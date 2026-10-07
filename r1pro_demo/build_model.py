"""场景组装层：编译 models/home_scene.xml 并提供命名 id 查询（方案 5.1 契约）。"""

from __future__ import annotations

from pathlib import Path

import mujoco

PROJECT_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_XML = PROJECT_ROOT / "models" / "home_scene.xml"

# 跨文件命名契约（方案 5.3，不得擅自改名）
MUG5_BODY = "body_obj_mug_5"
MUG6_BODY = "body_obj_mug_6"
TARGET_SITE = "target_place_site"
GRASP_SITE = "grasp_site"
BASE_JOINTS = ("base_slide_x", "base_slide_y", "base_hinge_z")


def build(xml_path: str | Path = DEFAULT_XML) -> mujoco.MjModel:
    """编译主场景 XML -> MjModel。路径缺省为工作区 models/home_scene.xml。"""
    xml_path = Path(xml_path)
    if not xml_path.is_absolute():
        xml_path = PROJECT_ROOT / xml_path
    return mujoco.MjModel.from_xml_path(str(xml_path))


class NamedModel:
    """mujoco.mj_name2id 的薄封装：名字 -> id 缓存查询。"""

    def __init__(self, model: mujoco.MjModel) -> None:
        self.model = model
        self._cache: dict[tuple[int, str], int] = {}

    def _lookup(self, obj_type: int, name: str) -> int:
        key = (obj_type, name)
        if key not in self._cache:
            obj_id = mujoco.mj_name2id(self.model, obj_type, name)
            if obj_id < 0:
                raise KeyError(f"name not found in model: {name!r}")
            self._cache[key] = obj_id
        return self._cache[key]

    # ---- id 查询 ----
    def joint_id(self, name: str) -> int:
        return self._lookup(mujoco.mjtObj.mjOBJ_JOINT, name)

    def actuator_id(self, name: str) -> int:
        return self._lookup(mujoco.mjtObj.mjOBJ_ACTUATOR, name)

    def body_id(self, name: str) -> int:
        return self._lookup(mujoco.mjtObj.mjOBJ_BODY, name)

    def geom_id(self, name: str) -> int:
        return self._lookup(mujoco.mjtObj.mjOBJ_GEOM, name)

    def site_id(self, name: str) -> int:
        return self._lookup(mujoco.mjtObj.mjOBJ_SITE, name)

    # ---- 常用快捷量 ----
    @property
    def nq(self) -> int:
        return self.model.nq

    @property
    def nv(self) -> int:
        return self.model.nv

    @property
    def nu(self) -> int:
        return self.model.nu

    def joint_names(self) -> list[str]:
        return [
            mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, i)
            for i in range(self.model.njnt)
        ]

    def actuator_names(self) -> list[str]:
        return [
            mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
            for i in range(self.model.nu)
        ]

    def joint_qpos_adr(self, name: str) -> int:
        return int(self.model.jnt_qposadr[self.joint_id(name)])

    def joint_dof_adr(self, name: str) -> int:
        return int(self.model.jnt_dofadr[self.joint_id(name)])

    def actuator_for_joint(self, joint_name: str) -> int:
        """按命名契约 act_<joint> 反查执行器 id。"""
        return self.actuator_id(f"act_{joint_name}")
