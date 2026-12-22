from glob import glob
import os
from setuptools import setup

package_name = 'ground_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
        (
            os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*launch.[pxy][yma]*')),
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob(os.path.join('config', '*.yaml')),
        ),
    ],
    install_requires=['setuptools', 'PyYAML', 'numpy'],
    zip_safe=True,
    maintainer='Swarm GCS Maintainer',
    maintainer_email='noreply@example.org',
    description='Multi-drone Swarm Ground Control Station, Pre-Flight Validator, WebSocket and MJPEG ROS 2 bridges',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'websocket_server = ground_control.websocket_server:main',
            'video_server = ground_control.video_server:main',
            'preflight_validator = ground_control.preflight_validator_node:main',
            'msp_probe = ground_control.msp_probe:main',
            'web_server = ground_control.web_server:main',
        ],
    },
)
