import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'tb3_auto_mapping'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        (
            'share/' + package_name,
            ['package.xml'],
        ),

        # Real / shared
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py'),
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml') + glob('config/*.xml'),
        ),
        (
            os.path.join('share', package_name, 'behavior_trees'),
            glob('behavior_trees/*.xml'),
        ),
        (
            os.path.join('share', package_name, 'rviz'),
            glob('rviz/*.rviz'),
        ),
        (
            os.path.join('share', package_name, 'scripts'),
            glob('scripts/*.sh') + ['scripts/tb3_real_project'],
        ),

        # Simulation only
        (
            os.path.join('share', package_name, 'simulation', 'launch'),
            glob('simulation/launch/*.launch.py'),
        ),
        (
            os.path.join('share', package_name, 'simulation', 'config'),
            glob('simulation/config/*.yaml') + glob('simulation/config/*.xml'),
        ),
        (
            os.path.join('share', package_name, 'simulation', 'worlds'),
            glob('simulation/worlds/*.world'),
        ),
        (
            os.path.join('share', package_name, 'simulation', 'rviz'),
            glob('simulation/rviz/*.rviz'),
        ),
        (
            os.path.join('share', package_name, 'simulation', 'scripts'),
            glob('simulation/scripts/*.sh'),
        ),
    ],
    install_requires=['setuptools'],
    scripts=['scripts/tb3_real_project'],
    zip_safe=True,
    maintainer='anthony',
    maintainer_email='anthony@todo.todo',
    description='TurtleBot3 autonomous mapping and exploration',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'frontier_explorer = tb3_auto_mapping.frontier_explorer:main',
            'fleet_traffic = tb3_auto_mapping.fleet_traffic:main',
            'real_readiness_check = tb3_auto_mapping.readiness_check:main',
            'goal_motion_validator = tb3_auto_mapping.goal_motion_validator:main',
        ],
    },
)