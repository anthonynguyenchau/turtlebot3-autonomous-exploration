import numpy as np


def detect_frontier_mask(grid: np.ndarray) -> np.ndarray:
    """Return mask of free cells adjacent to unknown cells."""
    grid = np.asarray(grid)

    if grid.ndim != 2:
        raise ValueError("grid must be a 2D array")

    free = grid == 0
    unknown = grid == -1

    adjacent_unknown = np.zeros_like(unknown, dtype=bool)

    adjacent_unknown[1:, :] |= unknown[:-1, :]
    adjacent_unknown[:-1, :] |= unknown[1:, :]
    adjacent_unknown[:, 1:] |= unknown[:, :-1]
    adjacent_unknown[:, :-1] |= unknown[:, 1:]

    return free & adjacent_unknown


def frontier_cells(grid: np.ndarray) -> np.ndarray:
    """Return frontier cells as [row, column] coordinates."""
    return np.argwhere(detect_frontier_mask(grid))
