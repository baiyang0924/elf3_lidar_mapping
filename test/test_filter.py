import numpy as np
from elf3_map.geometry import crop, matrix


def test_rotating_link_and_scene_labels():
    points = np.array(
        [[0.03, 0.0, 0.0], [0.5, 0.0, 0.0], [1.1, 0.0, 0.0], [1.0, 1.0, 0.0]]
    )
    box = [("arm", np.eye(4), np.full(3, -0.08), np.full(3, 0.08))]
    keep, torso = crop(points, np.eye(4), {"arm": matrix([0.5, 0, 0])}, box)
    assert keep.tolist() == [False, False, True, True]
    keep, _ = crop(points, np.eye(4), {"arm": matrix([1.1, 0, 0])}, box)
    assert keep.tolist() == [False, True, False, True]
