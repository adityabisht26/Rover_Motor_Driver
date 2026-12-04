from glob import glob

from setuptools import setup

package_name = 'rover_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name, package_name + '.dashboard', package_name + '.dashboard.panels'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Rover team',
    maintainer_email='todo@example.com',
    description='Keyboard teleoperation with camera picture, a telemetry dashboard, the USB serial bridge to '
                'the Teensy 4.1 motor controller and a webcam publisher.',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'teleop_key = rover_control.teleop_key:main',
            'dashboard = rover_control.teleop_key:dashboard',
            'teensy_bridge = rover_control.teensy_bridge:main',
            'webcam_stream = rover_control.webcam_stream:main',
        ],
    },
)
