import numpy as np
import yaml
from elf3_map.scene import views
from elf3_map.registration import MapStore
from elf3_map.terrain import Terrain
from elf3_map.storage import save


def test_gicp_and_height_export(tmp_path):
    store = MapStore(0.075)
    for i, (scan, pose) in enumerate(views()):
        guess = pose.copy()
        if i:
            guess[0, 3] += 0.035
        assert store.add(scan, guess), store.last_error
        assert np.linalg.norm(store.pose[:3, 3] - pose[:3, 3]) < 0.03
    levels = np.unique(np.round(store.points[:, 2], 2))
    assert any(abs(levels - 0.16) < 0.02) and any(abs(levels - 0.32) < 0.02)
    grid = Terrain(store.points, 0.0)
    out = save(tmp_path, store.points, grid, {"来源": "合成"})
    assert {p.suffix for p in out.iterdir()} == {".pcd", ".pgm", ".yaml", ".json"}
    header, data = (out / "map.pcd").read_bytes().split(b"DATA binary\n", 1)
    assert f"POINTS {len(store.points)}\n".encode() in header
    np.testing.assert_allclose(
        np.frombuffer(data, dtype="<f4").reshape(-1, 3), store.points, atol=1e-6
    )
    meta = yaml.safe_load((out / "map.yaml").read_text())
    assert meta["origin"][:2] == grid.origin.tolist() and meta["resolution"] == grid.res
    h, w = grid.occupancy.shape
    pgm = (out / meta["image"]).read_bytes()
    magic, dims, peak, pixels = pgm.split(b"\n", 3)
    assert (magic, dims, peak) == (b"P5", f"{w} {h}".encode(), b"255")
    expected = np.where(grid.occupancy < 0, 205, np.where(grid.occupancy == 0, 254, 0))
    np.testing.assert_array_equal(
        np.frombuffer(pixels, "u1").reshape(h, w)[::-1], expected
    )
    count = len(store.points)
    assert not store.add(scan, pose + np.diag([0.0, 0.0, 0.0, np.nan]))
    assert len(store.points) == count
    far = pose.copy()
    far[:3, 3] += 100.0
    assert not store.add(scan, far)
    assert len(store.points) == count
