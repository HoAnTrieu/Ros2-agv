import os
from glob import glob
from setuptools import setup

package_name = 'mecanum_base'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AGV Mecanum Project',
    maintainer_email='maintainer@example.invalid',
    description='Base controller and EKF bringup for 4-wheel Mecanum AGV',
    license='MIT',
    entry_points={
        'console_scripts': [
            'mecanum_base_node = mecanum_base.mecanum_base_node:main',
            'teleop_gamepad = mecanum_base.teleop_gamepad_node:main',
        ],
    },
)
