import numpy as np

from tb3_exploration.frontier_clusterer import cluster_frontiers


def test_two_separate_clusters():
    cells = np.array([
        [0, 0], [0, 1], [1, 1],
        [10, 10], [10, 11], [11, 11], [11, 10],
        [30, 30],
    ])

    clusters = cluster_frontiers(cells, min_cluster_size=3)

    assert len(clusters) == 2
    assert [c['information_gain'] for c in clusters] == [3, 4]
    assert np.allclose(clusters[0]['centroid'], [1/3, 2/3])
    assert np.allclose(clusters[1]['centroid'], [10.5, 10.5])
