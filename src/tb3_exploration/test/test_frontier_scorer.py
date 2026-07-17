from tb3_exploration.frontier_scorer import score_frontiers


def test_higher_gain_wins_at_same_distance():
    clusters = [
        {'centroid': [0, 2], 'information_gain': 4},
        {'centroid': [0, -2], 'information_gain': 10},
    ]

    ranked = score_frontiers(
        clusters,
        heading_weight=0.0,
    )

    assert ranked[0]['information_gain'] == 10


def test_nearer_frontier_wins_at_same_gain():
    clusters = [
        {'centroid': [0, 8], 'information_gain': 5},
        {'centroid': [0, 2], 'information_gain': 5},
    ]

    ranked = score_frontiers(
        clusters,
        heading_weight=0.0,
    )

    assert ranked[0]['centroid'] == [0, 2]
    assert ranked[0]['score'] > ranked[1]['score']
