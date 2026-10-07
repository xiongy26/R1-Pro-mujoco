"""JSONL 运行日志与 result.json 落盘（方案 5.2 契约）。"""

from __future__ import annotations

import json
import time
from pathlib import Path


class RunLogger:
    """evidence/run_log.jsonl 追加写 + evidence/result.json 收尾写。"""

    def __init__(self, out_dir: str | Path) -> None:
        self.out_dir = Path(out_dir)
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.log_path = self.out_dir / "run_log.jsonl"
        self.result_path = self.out_dir / "result.json"
        self._fh = open(self.log_path, "w", encoding="utf-8")
        self.wall_start = time.perf_counter()

    def log(self, record: dict) -> None:
        """追加一条 JSON 记录并立即落盘（崩溃时保留已写内容）。"""
        self._fh.write(json.dumps(record, ensure_ascii=False) + "\n")

    def finish(self, result: dict) -> None:
        """写 result.json 并关闭日志文件。wall_time_s 就地写入调用方传入的 dict
        （run_demo 收尾打印依赖它，不能写副本）。"""
        self._fh.flush()
        self._fh.close()
        result["wall_time_s"] = round(time.perf_counter() - self.wall_start, 2)
        with open(self.result_path, "w", encoding="utf-8") as f:
            json.dump(result, f, ensure_ascii=False, indent=1)
