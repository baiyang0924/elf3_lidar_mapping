"""导出系统时间线。只允许导出已知事件分类与时间，避免携带任意日志正文中的标识符。"""

import os
from pathlib import Path
import re
import json
from datetime import datetime, timezone
from zipfile import ZipFile, ZIP_DEFLATED


def records(file):
    names = [
        ("TF", r"变换|transform"),
        ("点云", r"点云|cloud"),
        ("电池", r"电池|battery"),
        ("规划", r"规划|路径|planner"),
        ("异常", r"error|failed|异常"),
        ("启动", r"started|启动"),
        ("停止", r"stopp|急停|停止"),
    ]
    with file.open(errors="replace", encoding="utf-8") as stream:
        for line in stream:
            match = re.search(r"\[(\d{10}(?:\.\d+)?)\]|^\s*(\d{10}\.\d+)", line)
            if match:
                ts = datetime.fromtimestamp(
                    float(match[1] or match[2]), timezone.utc
                ).isoformat()
            else:
                iso = re.search(
                    r"\d{4}-\d\d-\d\d[T ]\d\d:\d\d:\d\d(?:\.\d+)?(?:Z|[+-]\d\d:\d\d)?",
                    line,
                )
                if not iso:
                    continue
                ts = (
                    datetime.fromisoformat(iso[0].replace("Z", "+00:00"))
                    .astimezone(timezone.utc)
                    .isoformat()
                )
            yield json.dumps(
                {
                    "UTC": ts,
                    "事件": next(
                        (n for n, k in names if re.search(k, line, re.I)), "其他"
                    ),
                },
                ensure_ascii=False,
            )


if __name__ == "__main__":
    root = Path(__file__).resolve().parents[1]
    dest = root / "runs"
    dest.mkdir(exist_ok=True)
    out = dest / (
        "日志-" + datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ") + ".zip"
    )
    with ZipFile(out, "x", ZIP_DEFLATED) as zipf:
        files = list(dest.glob("ros-*/**/*.log"))
        syslog = os.getenv("ELF3_SYSTEM_LOG")
        if syslog:
            files.append(Path(syslog))
        for i, f in enumerate(files):
            with zipf.open(
                f"{'系统' if str(f) == syslog else '建图'}-{i}.jsonl", "w"
            ) as stream:
                for line in records(f):
                    stream.write((line + "\n").encode())
    print(out)
