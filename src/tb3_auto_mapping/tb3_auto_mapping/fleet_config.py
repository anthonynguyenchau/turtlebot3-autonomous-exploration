"""Build namespaced simulation settings from one Burger and one Nav2 template."""
from copy import deepcopy
import math
import re
import xml.etree.ElementTree as ET


def validate_robots(robots):
    names = [r['name'] for r in robots]
    if not names or len(set(names)) != len(names):
        raise ValueError('Robot names must be unique and nonempty')
    for r in robots:
        if not re.fullmatch(r'[a-z][a-z0-9_]*', r['name']):
            raise ValueError('Robot names must start with a lowercase letter')
        if not all(math.isfinite(float(r[k])) for k in ('x', 'y', 'yaw')):
            raise ValueError('Spawn poses must be finite')
    for i, a in enumerate(robots):
        for b in robots[i+1:]:
            if math.hypot(a['x']-b['x'], a['y']-b['y']) < 0.5:
                raise ValueError('Spawn robots at least 0.5 m apart')


def robot_sdf(template, name):
    root = ET.fromstring(template)
    root.find('model').set('name', name)
    def put(parent, tag, value):
        element = parent.find(tag)
        if element is None:
            element = ET.SubElement(parent, tag)
        element.text = value
    for plugin in root.iter('plugin'):
        ros = plugin.find('ros')
        if ros is None:
            ros = ET.SubElement(plugin, 'ros')
        put(ros, 'namespace', '/' + name)
        for source in ('/tf', '/tf_static'):
            ET.SubElement(ros, 'remapping').text = source + ':=' + source
        filename = plugin.get('filename', '')
        if 'imu_sensor' in filename:
            put(plugin, 'frame_name', name + '/imu_link')
        if 'ray_sensor' in filename:
            put(plugin, 'frame_name', name + '/base_scan')
        if 'diff_drive' in filename:
            put(plugin, 'odometry_frame', name + '/odom')
            put(plugin, 'robot_base_frame', name + '/base_footprint')
    return ET.tostring(root, encoding='unicode')


def nav_params(template, robot, bt_path):
    name = robot['name']
    def rewrite(value):
        if isinstance(value, dict):
            return {k: rewrite(v) for k, v in value.items()}
        if isinstance(value, list):
            return [rewrite(v) for v in value]
        if isinstance(value, str):
            if value in ('odom', 'base_link', 'base_footprint', 'base_scan'):
                # odom_topic may also be absolute; the final topic is correct.
                return name + '/' + value
            if value in ('/scan', '/odom'):
                return '/' + name + value
        return value
    result = rewrite(deepcopy(template))
    for item in result.values():
        if isinstance(item, dict) and 'ros__parameters' in item:
            item['ros__parameters']['use_sim_time'] = True
    # Topic names and TF names have different namespace rules.
    for node in ('controller_server', 'velocity_smoother', 'bt_navigator'):
        result[node]['ros__parameters']['odom_topic'] = '/' + name + '/odom'
    amcl = result['amcl']['ros__parameters']
    amcl.update(map_topic='/map', set_initial_pose=True,
                initial_pose={'x': float(robot['x']), 'y': float(robot['y']),
                              'z': 0.0, 'yaw': float(robot['yaw'])},
                min_particles=200, max_particles=600, max_beams=60,
                laser_max_range=3.5, update_min_d=0.05, update_min_a=0.1)
    bt = result['bt_navigator']['ros__parameters']
    bt['default_nav_to_pose_bt_xml'] = bt_path
    for which in ('local_costmap', 'global_costmap'):
        cost = result[which][which]['ros__parameters']
        cost['use_sim_time'] = True
        # Both stacks see the same structural occupancy, plus live obstacles.
        cost['plugins'] = ['static_layer', 'obstacle_layer', 'inflation_layer']
        cost['static_layer'] = {
            'plugin': 'nav2_costmap_2d::StaticLayer', 'map_topic': '/adaptive_map',
            'map_subscribe_transient_local': True, 'first_map_only': False}
    return {name: result}


def write_reference_map(world_path, directory):
    """Rasterize this test world's axis-aligned box collisions into a reference map.

    Reject unsupported geometry rather than silently produce an incomplete map.
    Ground/sun are includes; only explicit static box models are accepted here.
    """
    from pathlib import Path
    import yaml
    boxes = []
    root = ET.parse(world_path).getroot()
    for model in root.findall('./world/model'):
        pose = [float(v) for v in model.findtext('pose', '0 0 0 0 0 0').split()]
        if any(abs(v) > 1e-9 for v in pose[3:]):
            raise ValueError('Reference-map builder requires axis-aligned models')
        for collision in model.findall('./link/collision'):
            size = collision.findtext('./geometry/box/size')
            if size is None or collision.find('pose') is not None:
                raise ValueError('Reference-map builder expects unoffset box collisions')
            sx, sy, sz = map(float, size.split())
            boxes.append((pose[0], pose[1], sx/2, sy/2))
    resolution, width, height, ox, oy = 0.05, 112, 92, -2.8, -2.3
    pixels = bytearray()
    for row in reversed(range(height)):
        y = oy + (row + 0.5)*resolution
        for col in range(width):
            x = ox + (col + 0.5)*resolution
            occupied = any(abs(x-bx) <= hx+resolution/2 and
                           abs(y-by) <= hy+resolution/2 for bx, by, hx, hy in boxes)
            pixels.append(0 if occupied else 254)
    image = Path(directory) / 'reference.pgm'
    image.write_bytes(f'P5\n{width} {height}\n255\n'.encode() + pixels)
    config = Path(directory) / 'reference.yaml'
    config.write_text(yaml.safe_dump({
        'image': str(image), 'resolution': resolution, 'origin': [ox, oy, 0.0],
        'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.25}))
    return str(config)
