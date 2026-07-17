import math


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def score_frontiers(
    clusters,
    robot_xy=(0.0, 0.0),
    robot_yaw=0.0,
    gain_weight=1.0,
    distance_weight=1.0,
    heading_weight=0.2,
):
    results = []
    robot_x, robot_y = robot_xy

    for cluster in clusters:
        row, col = cluster['centroid']

        dx = float(col) - robot_x
        dy = float(row) - robot_y

        distance = math.hypot(dx, dy)
        target_yaw = math.atan2(dy, dx)
        heading_error = abs(
            normalize_angle(target_yaw - robot_yaw)
        )

        information_gain = float(cluster['information_gain'])

        score = (
            gain_weight * information_gain
            - distance_weight * distance
            - heading_weight * heading_error
        )

        result = dict(cluster)
        result['distance'] = distance
        result['heading_error'] = heading_error
        result['score'] = score
        results.append(result)

    return sorted(
        results,
        key=lambda item: item['score'],
        reverse=True,
    )
