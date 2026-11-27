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
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Swarm GCS Maintainer',
    maintainer_email='noreply@example.org',
    description='Multi-drone Swarm Ground Control Station WebSocket and MJPEG ROS 2 bridges',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'websocket_server = ground_control.websocket_server:main',
            'video_server = ground_control.video_server:main',
        ],
    },
)
