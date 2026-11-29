from setuptools import setup
import os
from glob import glob
package_name = 'plutoserver'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[py][yma]*')))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Swarm Maintainer',
    maintainer_email='noreply@example.org',
    description='ROS 2 telemetry receiver and keyboard command server for Pluto 1.2',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'plutoserver = plutoserver.PlutoServer:main',
            'plutoreceivedata = plutoserver.RequestData:main',
            'keyCommand = plutoserver.key_command:main',
            'keyHandling = plutoserver.key_handling:main',
        ],
    },
)
