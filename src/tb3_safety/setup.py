from setuptools import find_packages, setup

package_name = 'tb3_safety'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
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
            'cmd_watchdog = tb3_safety.cmd_watchdog:main',
            'cmd_vel_safety_filter = tb3_safety.cmd_vel_safety_filter:main',
            'watchdog_test_pub = tb3_safety.watchdog_test_pub:main',
        ],
    },
)
