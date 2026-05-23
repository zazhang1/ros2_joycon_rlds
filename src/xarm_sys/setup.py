from setuptools import setup

package_name = 'xarm_sys_ros2'

setup(
    name=package_name,
    version='0.0.1',
    packages=[],
    py_modules=[
        'xarm_joycon_node',
        'cam_pub_node',
        'episode_recorder_node',
    ],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/xarm_joycon_rlds.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='ROS2 port of joycon + xArm + RLDS pipeline',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'xarm_joycon_node = xarm_joycon_node:main',
            'cam_pub_node = cam_pub_node:main',
            'episode_recorder_node = episode_recorder_node:main',
        ],
    },
)
