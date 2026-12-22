import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'camera_calibration'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='DronaAv',
    maintainer_email='nobody@example.com',
    description='ChArUco camera calibration for overhead ArUco localization camera.',
    license='GPL-3.0-or-later',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'calibrate_charuco = camera_calibration.calibrate_charuco:main',
            'trajectory_error_logger = camera_calibration.trajectory_error_logger:main',
            'v4l2_camera_settings = camera_calibration.v4l2_settings:main',
        ],
    },
)