import numpy as np
from elf3_map.scene import views
from elf3_map.registration import MapStore
from elf3_map.terrain import Terrain
from elf3_map.storage import save

def test_gicp_and_height_export(tmp_path):
    store = MapStore(.075)
    for i, (scan, pose) in enumerate(views()):
        guess = pose.copy()
        if i:
            guess[0, 3] += .035
        assert store.add(scan, guess), store.last_error
        assert np.linalg.norm(store.pose[:3, 3] - pose[:3, 3]) < .03
    levels = np.unique(np.round(store.points[:, 2], 2))
    assert any(abs(levels-.16) < .02) and any(abs(levels-.32) < .02)
    grid = Terrain(store.points, 0.)
    out = save(tmp_path, store.points, grid, {"来源":"合成"})
    assert {p.suffix for p in out.iterdir()} == {".pcd", ".pgm", ".yaml", ".json"}
    count = len(store.points)
    assert not store.add(scan, pose + np.diag([0., 0., 0., np.nan]))
    assert len(store.points) == count
