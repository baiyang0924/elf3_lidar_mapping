import numpy as np
from elf3_map.scene import room
from elf3_map.terrain import Terrain
from elf3_map.planning import route, smooth, velocity


def test_step_beam_gap_and_frontier():
    pts = room()
    hole = (np.abs(pts[:, 0]) < 0.18) & (np.abs(pts[:, 1] - 1.1) < 0.22)
    grid = Terrain(pts[~hole], 0.0)
    for xy in [[3.0, 1.3], [1.5, -1.5], [0.0, 1.1], [-1.95, 0.0]]:
        assert not grid.safe[grid.cell(xy)]
    path = route(grid, [0.0, 0.0])
    assert len(path) >= 2
    assert all(grid.clear(a, b) for a, b in zip(path, path[1:]))
    assert not smooth(grid, [[0.0, 0.0], [3.0, 1.3]])
    assert route(grid, [100.0, 0.0]) == []
    assert velocity([[0.0, 0.0], [0.0, 1.0]], np.zeros(2), 0)[0] == 0


def test_missing_overhead_and_side_support():
    pts = room()
    roof_gap = (
        (pts[:, 2] > 1.6) & (np.abs(pts[:, 0]) < 0.23) & (np.abs(pts[:, 1]) < 0.23)
    )
    g = Terrain(pts[~roof_gap], 0.0)
    assert not g.safe[g.cell([0.0, 0.0])]
    foot_gap = (
        (np.abs(pts[:, 0]) < 0.18)
        & (np.abs(pts[:, 1] - 0.24) < 0.09)
        & (pts[:, 2] < 0.05)
    )
    g = Terrain(pts[~foot_gap], 0.0)
    assert not g.safe[g.cell([0.0, 0.0])]
