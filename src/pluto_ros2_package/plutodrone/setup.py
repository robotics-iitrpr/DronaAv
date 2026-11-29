from setuptools import setup
from glob import glob
import os

package_name = 'plutodrone'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Swarm Maintainer',
    maintainer_email='noreply@example.org',
    description='ROS 2 MSP driver for Pluto 1.2 (MagisV2) nano-quadrotors',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'plutonode = plutodrone.PlutoNode:main',
            'pluto_config_wifi = plutodrone.pluto_config_wifi:main',
],
    },
)
