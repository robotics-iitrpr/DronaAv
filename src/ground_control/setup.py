from glob import glob
import os
from setuptools import setup

package_name = 'ground_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'web'), glob('web/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='malay',
    maintainer_email='malayp003@gmail.com',
    description='Ground control Pre-Flight Validation & WebSocket GCS package',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'websocket_server = ground_control.websocket_server:main',
            'msp_probe = ground_control.msp_probe:main',
            'mock_preflight_sim = ground_control.mock_preflight_sim:main',
        ],
    },
)
