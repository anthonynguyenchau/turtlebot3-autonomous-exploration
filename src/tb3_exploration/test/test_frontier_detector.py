import numpy as np

from tb3_exploration.frontier_detector import (
    detect_frontier_mask,
    frontier_cells,
)


def test_detect_frontiers():
    grid = np.array([
        [-1, -1, -1, -1, -1],
        [-1,  0,  0, 100, -1],
        [-1,  0,  0, 100, -1],
        [-1,  0,  0,   0, -1],
        [-1, -1, -1, -1, -1],
    ])

    expected = {
        (1, 1), (1, 2), (2, 1),
        (3, 1), (3, 2), (3, 3),
    }

    result = set(map(tuple, frontier_cells(grid)))

    assert result == expected
    assert detect_frontier_mask(grid).dtype == bool


def test_reject_non_2d_grid():
    grid = np.array([0, -1, 0])

    try:
        detect_frontier_mask(grid)
        assert False
    except ValueError:
        assert True
