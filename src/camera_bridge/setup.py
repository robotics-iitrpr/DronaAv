from setuptools import setup
from glob import glob
import os

package_name = 'camera_bridge'

setup(
    name=package_name,
    version='0.0.1',

    packages=[package_name],

    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),

        (
            'share/' + package_name,
            ['package.xml']
        ),

        (
            'share/' + package_name + '/web',
            glob('web/*')
        ),
    ],

    install_requires=['setuptools', 'numpy'],

    zip_safe=True,

    maintainer='Project Maintainer',
    maintainer_email='maintainer@example.org',

    description='Browser webcam to ROS 2 image bridge',

    license='Apache-2.0',

    entry_points={
        'console_scripts': [
            'camera_server = camera_bridge.camera_server:main',
        ],
    },
)