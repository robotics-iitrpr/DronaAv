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
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='DronaAv',
    maintainer_email='nobody@example.com',
    description='Offboard cascaded position-velocity trajectory controller for Pluto 1.2 (MagisV2) drones.',
    license='GPL-3.0-or-later',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'trajectory_controller = pluto_trajectory_controller.trajectory_controller_node:main',
            'circular_wave_planner = pluto_trajectory_controller.circular_wave_planner:main',
            'move_x_planner = pluto_trajectory_controller.move_x_planner:main',
            'hover_planner = pluto_trajectory_controller.hover_planner:main',
            'swarm_hover_planner = pluto_trajectory_controller.swarm_hover_planner:main',
            'unified_healing_swarm = pluto_trajectory_controller.unified_healing_swarm:main',
            'test_logger = pluto_trajectory_controller.test_logger:main',
            'pid_tuner_gui = pluto_trajectory_controller.pid_tuner_gui:main',
        ],
    },
)