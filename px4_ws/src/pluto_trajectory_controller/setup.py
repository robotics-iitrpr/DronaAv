import os
from glob import glob
from setuptools import setup

package_name = 'pluto_trajectory_controller'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (
            os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*launch.[pxy][yma]*')),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='example',
    maintainer_email='example@example.com',
    description='PX4 SITL trajectory planner bridge and offboard controller.',
    license='GPL-3.0-or-later',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'trajectory_controller = pluto_trajectory_controller.trajectory_controller_node:main',
            'trajectory_monitor = pluto_trajectory_controller.trajectory_monitor_node:main',
            'trajectory_path_monitor = pluto_trajectory_controller.trajectory_path_monitor_node:main',
            'collinearity_monitor = pluto_trajectory_controller.collinearity_monitor_node:main',
            'concyclicity_monitor = pluto_trajectory_controller.concyclicity_monitor_node:main',
            'circular_wave_planner = pluto_trajectory_controller.circular_wave_planner:main',
            'move_x_planner = pluto_trajectory_controller.move_x_planner:main',
            'hover_planner = pluto_trajectory_controller.hover_planner:main',
            'line_formation_planner = pluto_trajectory_controller.line_formation_planner:main',
            'circular_formation_planner = pluto_trajectory_controller.circular_formation_planner:main',
            'test_logger = pluto_trajectory_controller.test_logger:main',
            'trajectory_metrics = pluto_trajectory_controller.trajectory_metrics_node:main',
        ],
    },
)
