import numpy as np

from tb3_exploration.frontier_detector import frontier_cells
from tb3_exploration.frontier_clusterer import cluster_frontiers
from tb3_exploration.frontier_scorer import score_frontiers


def test_frontier_pipeline_selects_best_goal():
    grid = np.full((12, 18), 100, dtype=int)

    # Small frontier near the robot: 3 cells.
    grid[2:5, 2:5] = 0
    grid[1, 2:5] = -1

    # Larger frontier farther from the robot: 5 cells.
    grid[7:10, 10:15] = 0
    grid[6, 10:15] = -1

    cells = frontier_cells(grid)
    clusters = cluster_frontiers(cells, min_cluster_size=3)

    ranked = score_frontiers(
        clusters,
        robot_xy=(0.0, 0.0),
        robot_yaw=0.0,
        gain_weight=2.0,
        distance_weight=0.1,
        heading_weight=0.0,
    )

    assert len(clusters) == 2
    assert len(ranked) == 2

    selected = ranked[0]

    assert selected['information_gain'] == 5
    assert np.allclose(selected['centroid'], [7.0, 12.0])

    print(
        f"selected_goal={selected['centroid'].tolist()}, "
        f"gain={selected['information_gain']}, "
        f"score={selected['score']:.3f}"
    )
