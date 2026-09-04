import os
from glob import glob

from setuptools import find_packages, setup


package_name = 'tb3_mission'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        (
            os.path.join('share', package_name),
            ['package.xml'],
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py'),
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml'),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='anthony',
    maintainer_email='anthony@local',
    description='Mission state, completion, battery and map-save orchestration',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mission_manager = tb3_mission.mission_manager:main',
            'battery_simulator = tb3_mission.battery_simulator:main',
            'fault_injector = tb3_mission.fault_injector:main',
            'architecture_audit = tb3_mission.architecture_audit:main',
        ],
    },
)
