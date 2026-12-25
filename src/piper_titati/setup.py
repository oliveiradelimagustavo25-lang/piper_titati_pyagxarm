from setuptools import find_packages, setup

package_name = 'piper_titati'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=('test',)),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/piper.launch.py']),
        ('share/' + package_name + '/config', ['config/teleop.yaml']),
    ],
    install_requires=['setuptools', 'ruckig==0.12.2', 'pyAgxArm==1.0.0', 'piper_sdk==0.7.0a1'],
    tests_require=['pytest'],
    zip_safe=False,
    maintainer='robot',
    maintainer_email='robot@example.invalid',
    description='Standalone ROS 2 teleoperation and CAN interface for the PiPER arm.',
    license='UNLICENSED',
    entry_points={
        'console_scripts': [
            'piper_end_pose_node = piper_titati.piper_end_pose_node:main',
            'piper_joy_pose_node = piper_titati.piper_joy_pose_node:main',
            'piper_can_observer = piper_titati.piper_can_observer:main',
            'piper_gravity_calibrator = piper_titati.piper_gravity_calibrator:main',
        ],
    },
)
