"""离屏渲染工具（R5 阶梯：egl -> osmesa -> glfw 隐藏窗口）。

必须在 import mujoco 之前调用 setup_gl()。所有入口脚本（run_demo /
run_viewer / scripts/*）遵循此顺序。
"""

from __future__ import annotations

import os
from pathlib import Path

_GL_INITIALIZED = False


def setup_gl() -> str:
    """按阶梯设置 MUJOCO_GL，返回最终采用的后端名。

    只设置环境变量，不 import mujoco；调用方随后再 import mujoco。
    """
    global _GL_INITIALIZED
    if _GL_INITIALIZED:
        return os.environ.get("MUJOCO_GL", "egl")
    chosen = os.environ.get("MUJOCO_GL", "")
    if not chosen:
        # 默认走 EGL；若导入失败由调用方捕获后显式降级重试（见 _import_with_gl）
        os.environ["MUJOCO_GL"] = chosen = "egl"
    _GL_INITIALIZED = True
    return chosen


def import_mujoco_with_fallback():
    """带 GL 后端阶梯的 mujoco 导入：egl -> osmesa -> glfw。

    成功返回 mujoco 模块；全部失败抛出最后一个 ImportError。
    """
    import importlib

    last_err: Exception | None = None
    for backend in ("egl", "osmesa", "glfw"):
        os.environ["MUJOCO_GL"] = backend
        try:
            return importlib.import_module("mujoco")
        except Exception as exc:  # noqa: BLE001 - 后端可能以任意方式失败
            last_err = exc
            # 后端失败时必须清掉已部分初始化的模块缓存再试下一个
            for mod_name in [m for m in list(__import__("sys").modules) if m.startswith("mujoco")]:
                del __import__("sys").modules[mod_name]
    raise ImportError(f"no usable MuJoCo GL backend (egl/osmesa/glfw): {last_err}")


def render_frame(
    model,
    data,
    camera: str | int,
    out_path: str | Path | None = None,
    size: tuple[int, int] = (640, 480),
):
    """渲染一帧；out_path 为 None 时仅返回数组（用于非全黑校验）。"""
    import mujoco

    renderer = mujoco.Renderer(model, height=size[1], width=size[0])
    try:
        renderer.update_scene(data, camera=camera)
        pixels = renderer.render()
    finally:
        renderer.close()
    if out_path is not None:
        _save_png(pixels, Path(out_path))
    return pixels


def _save_png(pixels, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    try:
        from PIL import Image  # type: ignore

        Image.fromarray(pixels).save(path)
        return
    except ImportError:
        pass
    # 无 PIL 时退回 mujoco 自带 png 写入（通过 mjr_ 不便，改用最小 PNG 编码）
    import struct
    import zlib

    h, w = pixels.shape[:2]
    raw = b"".join(b"\x00" + pixels[y].tobytes() for y in range(h))

    def chunk(tag: bytes, payload: bytes) -> bytes:
        data = tag + payload
        return struct.pack(">I", len(payload)) + data + struct.pack(">I", zlib.crc32(data))

    png = (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
        + chunk(b"IDAT", zlib.compress(raw))
        + chunk(b"IEND", b"")
    )
    path.write_bytes(png)


def is_blank(pixels, threshold: float = 2.0) -> bool:
    """非全黑/全白判定：像素标准差过低视为空白帧。"""
    return float(pixels.std()) < threshold
