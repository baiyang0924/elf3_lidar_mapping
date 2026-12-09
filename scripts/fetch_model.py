"""取指定提交的官方模型，只保存运行所需的 URDF 与网格。"""

import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
from urllib.request import urlopen

REV = "9e6b996fb7bfa16ef068b830cb3549a2e09aa437"
REPO = "bxirobotics/bxi_controller_ros2"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--variant",
        choices=["elf3_dof31_head1", "elf3_dof31_head2"],
        default="elf3_dof31_head1",
    )
    variant = ap.parse_args().variant
    prefix = f"resources/{variant}/urdf/"
    dest = Path(__file__).resolve().parents[1] / "models" / variant
    listing = json.load(
        urlopen(
            f"https://api.github.com/repos/{REPO}/git/trees/{REV}?recursive=1",
            timeout=40,
        )
    )
    files = [
        x
        for x in listing["tree"]
        if x["type"] == "blob" and x["path"].startswith(prefix)
    ]
    if not files or listing.get("truncated"):
        raise RuntimeError("未取得完整的官方模型清单")

    def fetch(entry):
        path = dest / entry["path"][len(prefix) :]
        path.parent.mkdir(parents=True, exist_ok=True)

        def digest(data):
            return hashlib.sha1(f"blob {len(data)}\0".encode() + data).hexdigest()

        if path.exists() and digest(path.read_bytes()) == entry["sha"]:
            return
        for attempt in range(3):
            try:
                data = urlopen(
                    f"https://raw.githubusercontent.com/{REPO}/{REV}/{entry['path']}",
                    timeout=60,
                ).read()
                if digest(data) != entry["sha"]:
                    raise IOError("模型校验失败")
                path.write_bytes(data)
                return
            except OSError:
                if attempt == 2:
                    raise

    list(ThreadPoolExecutor(6).map(fetch, files))
    print(dest / (variant + ".urdf"))


if __name__ == "__main__":
    main()
