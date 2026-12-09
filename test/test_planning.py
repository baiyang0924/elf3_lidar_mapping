import numpy as np
from elf3_map.scene import room
from elf3_map.terrain import Terrain
from elf3_map.planning import route, smooth, velocity

def test_step_beam_gap_and_frontier():
    pts = room()
    hole = (np.abs(pts[:, 0]) < .18) & (np.abs(pts[:, 1]-1.1) < .22)
    grid = Terrain(pts[~hole], 0.)
    for xy in [[3., 1.3], [1.5, -1.5], [0., 1.1], [-1.95, 0.]]:
        assert not grid.safe[grid.cell(xy)]
    path = route(grid, [0., 0.])
    assert len(path) >= 2
    assert all(grid.clear(a, b) for a, b in zip(path, path[1:]))
    assert not smooth(grid, [[0., 0.], [3., 1.3]])
    assert route(grid, [100., 0.]) == []
    assert velocity([[0., 0.],[0., 1.]], np.zeros(2), 0)[0] == 0
