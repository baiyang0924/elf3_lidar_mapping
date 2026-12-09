"""测量本进程的阶段耗时、内存和 CPU，生成离线回放与机器可读记录。"""

import json, sys, time, platform, statistics, os

os.environ.update(
    OPENBLAS_NUM_THREADS="1",
    MKL_NUM_THREADS="1",
    OMP_NUM_THREADS="2",
    OMP_WAIT_POLICY="PASSIVE",
)
from pathlib import Path

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / "src/elf3_map"))
import numpy as np
import psutil
from elf3_map.geometry import crop
from elf3_map.scene import views
from elf3_map.registration import MapStore
from elf3_map.terrain import Terrain
from elf3_map.planning import route
from elf3_map.storage import save


def main():
    out = root / "evidence"
    out.mkdir(exist_ok=True)
    proc = psutil.Process()
    measurements = {}

    def measure(stage, fn):
        cpu = sum(proc.cpu_times()[:2])
        start = time.perf_counter()
        value = fn()
        elapsed = time.perf_counter() - start
        measurements.setdefault(stage, []).append(
            [elapsed, sum(proc.cpu_times()[:2]) - cpu, proc.memory_info().rss]
        )
        return value

    store, frames = MapStore(0.065), []
    removed = false_removed = total = scene_points = 0
    errors = []
    rng = np.random.default_rng(42)
    for i, (scene, pose) in enumerate(views()):
        body = rng.uniform([-0.10, -0.10, -0.12], [0.10, 0.10, 0.12], (550, 3))
        points = np.vstack([scene, body])
        mask, _ = measure(
            "P1 自体滤波",
            lambda: crop(
                points,
                np.eye(4),
                {"torso": np.eye(4)},
                [
                    (
                        "torso",
                        np.eye(4),
                        np.array([-0.10, -0.10, -0.12]),
                        np.array([0.10, 0.10, 0.12]),
                    )
                ],
            ),
        )
        removed += int((~mask[len(scene) :]).sum())
        total += len(body)
        false_removed += int((~mask[: len(scene)]).sum())
        scene_points += len(scene)
        guess = pose.copy()
        if i:
            guess[0, 3] += 0.035
        ok = measure("P2 GICP 与合图", lambda: store.add(points[mask], guess))
        if not ok:
            raise RuntimeError(store.last_error)
        errors.append(float(np.linalg.norm(store.pose[:3, 3] - pose[:3, 3])))
        terrain, path = measure(
            "P3 地形与路径", lambda: plan(store.points, pose[:2, 3])
        )
        if len(path) < 2:
            raise ValueError("合成场景缺少路径")

        def frame():
            from scipy.spatial.transform import Rotation

            xyz = store.points[:: max(1, int(np.ceil(len(store.points) / 4200)))]
            return dict(
                mode="demo",
                armed=False,
                points=xyz.round(3).tolist(),
                path=path,
                pose=[
                    *store.pose[:3, 3],
                    Rotation.from_matrix(store.pose[:3, :3]).as_euler("xyz")[2],
                ],
                battery=None,
                mapping=f"第 {i + 1} 个视角 · 已合并 {len(store.points):,} 点",
                reason="合成回放",
            )

        frames.append(
            json.loads(
                measure(
                    "P4 状态序列化", lambda: json.dumps(frame(), ensure_ascii=False)
                )
            )
        )
    folder = save(
        root / "runs",
        store.points,
        terrain,
        {"来源": "五视角合成回放", "配准位置误差米": errors},
    )
    report = {
        "平台": platform.platform(),
        "处理器": platform.processor(),
        "输入": "合成场景，非真机；点云已经生成，未运行 Point-LIO",
        "配准平移误差米": errors,
        "输入环境点": scene_points,
        "环境误删": false_removed,
        "自体点": total,
        "剔除自体点": removed,
        "合并点": len(store.points),
        "阶段": {},
    }
    for name, rows in measurements.items():
        secs, cpu, rss = zip(*rows)
        report["阶段"][name] = {
            "次数": len(rows),
            "平均毫秒": round(statistics.mean(secs) * 1000, 3),
            "处理吞吐Hz": round(len(rows) / sum(secs), 2),
            "CPU百分比_单核100": round(100 * sum(cpu) / sum(secs), 1),
            "采样RSS_MiB": round(max(rss) / 2**20, 1),
        }
    (out / "benchmark.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    html = (
        (root / "src/elf3_map/web/index.html")
        .read_text(encoding="utf-8")
        .replace(
            "<script>",
            "<script>window.ELF3_REPLAY="
            + json.dumps(frames, ensure_ascii=False)
            + ";</script><script>",
            1,
        )
    )
    (out / "replay.html").write_text(html, encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    print(folder)


def plan(pts, xy):
    g = Terrain(pts, 0.0)
    return g, route(g, xy)


if __name__ == "__main__":
    main()
