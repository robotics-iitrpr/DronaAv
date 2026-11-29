import os
from glob import glob
from setuptools import setup

package_name = 'pluto_localization'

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
    maintainer='Swarm Localization Maintainer',
    maintainer_email='noreply@example.org',
    description='Overhead-camera ArUco localization for Pluto drones (publishes /dN_odom).',
    license='GPL-3.0-or-later',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'aruco_localization = pluto_localization.aruco_localization_node:main',
            'calibrate_camera = pluto_localization.calibrate_camera:main',
        ],
    },
)
