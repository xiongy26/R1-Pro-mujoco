#!/usr/bin/env python3
"""入口 2：交互 viewer（方案 F5 / A6）。

用法：python3 run_viewer.py
有显示环境下打开 MuJoCo simulate 风格窗口，加载完整家庭场景，从 home 关键帧启动。
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent  # 本文件位于工作区根
sys.path.insert(0, str(PROJECT_ROOT))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--xml", default=str(PROJECT_ROOT / "models" / "home_scene.xml"))
    args = parser.parse_args()

    import mujoco  # 有显示环境时 glfw 后端
    import mujoco.viewer

    model = mujoco.MjModel.from_xml_path(args.xml)
    data = mujoco.MjData(model)
    if model.nkey > 0:
        mujoco.mj_resetDataKeyframe(model, data, 0)
        mujoco.mj_forward(model, data)
    print(f"[viewer] 加载 {args.xml}（关闭窗口即退出）")
    mujoco.viewer.launch(model, data)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
