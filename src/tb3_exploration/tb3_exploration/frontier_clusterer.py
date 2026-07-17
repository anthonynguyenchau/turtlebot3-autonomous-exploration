import numpy as np

NEIGHBORS = [
    (-1, -1), (-1, 0), (-1, 1),
    (0, -1),           (0, 1),
    (1, -1),  (1, 0),  (1, 1),
]


def cluster_frontiers(cells, min_cluster_size=3):
    remaining = {
        tuple(map(int, point))
        for point in np.asarray(cells)
    }
    clusters = []

    while remaining:
        stack = [remaining.pop()]
        group = []

        while stack:
            row, col = stack.pop()
            group.append((row, col))

            for dr, dc in NEIGHBORS:
                neighbor = (row + dr, col + dc)

                if neighbor in remaining:
                    remaining.remove(neighbor)
                    stack.append(neighbor)

        if len(group) >= min_cluster_size:
            array = np.asarray(group, dtype=int)
            clusters.append({
                'cells': array,
                'centroid': array.mean(axis=0),
                'information_gain': len(array),
            })

    return sorted(
        clusters,
        key=lambda cluster: tuple(cluster['centroid'])
    )
