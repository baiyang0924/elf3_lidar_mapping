import json
from pathlib import Path
from datetime import datetime, timezone
from uuid import uuid4
import numpy as np
import yaml


def save(root, points, terrain, meta):
    if not len(points):
        raise ValueError("没有可保存的点云")
    folder = Path(root).expanduser()
    folder.mkdir(parents=True, exist_ok=True)
    name = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ-") + uuid4().hex[:8]
    tmp = folder / ("." + name)
    tmp.mkdir()
    h, w = terrain.occupancy.shape
    with (tmp / "map.pcd").open("wb") as f:
        f.write(
            (
                f"VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(points)}\nDATA binary\n"
            ).encode()
        )
        f.write(np.asarray(points, dtype="<f4").tobytes())
    image = np.choose(
        np.where(terrain.occupancy < 0, 0, np.where(terrain.occupancy == 0, 1, 2)),
        [205, 254, 0],
    ).astype("u1")
    (tmp / "map.pgm").write_bytes(
        f"P5\n{w} {h}\n255\n".encode() + image[::-1].tobytes()
    )
    (tmp / "map.yaml").write_text(
        yaml.safe_dump(
            dict(
                image="map.pgm",
                resolution=terrain.res,
                origin=[*terrain.origin.tolist(), 0.0],
                negate=0,
                occupied_thresh=0.65,
                free_thresh=0.196,
            )
        ),
        encoding="utf-8",
    )
    (tmp / "session.json").write_text(
        json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    tmp.rename(folder / name)
    return folder / name
