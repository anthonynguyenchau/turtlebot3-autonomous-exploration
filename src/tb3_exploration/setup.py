from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'tb3_exploration'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='anthony',
    maintainer_email='anthony@local',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'exploration_manager = tb3_exploration.exploration_manager:main',
            'recovery_supervisor = tb3_exploration.recovery_supervisor:main',
            'adaptive_recovery_advisor = tb3_exploration.adaptive_recovery_advisor:main',
        ],
    },
)
