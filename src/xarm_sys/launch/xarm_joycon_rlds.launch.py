from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    xarm_ip = LaunchConfiguration('xarm_ip')
    control_real = LaunchConfiguration('control_real')
    cam1_index = LaunchConfiguration('cam1_index')
    cam2_index = LaunchConfiguration('cam2_index')
    save_dir = LaunchConfiguration('save_dir')
    manual_toggle_mode = LaunchConfiguration('manual_toggle_mode')
    screen_recording_enabled = LaunchConfiguration('screen_recording_enabled')
    save_format = LaunchConfiguration('save_format')

    return LaunchDescription([
        DeclareLaunchArgument('xarm_ip', default_value='192.168.1.199'),
        DeclareLaunchArgument('control_real', default_value='false'),
        DeclareLaunchArgument('cam1_index', default_value='4'),
        DeclareLaunchArgument('cam2_index', default_value='10'),
        DeclareLaunchArgument('save_dir', default_value='/data/ros2_joycon_rlds/demos'),
        DeclareLaunchArgument('manual_toggle_mode', default_value='true'),
        DeclareLaunchArgument('screen_recording_enabled', default_value='true'),
        DeclareLaunchArgument('save_format', default_value='npz'),
        Node(
            package='xarm_sys_ros2',
            executable='xarm_joycon_node',
            name='xarm_joycon_node',
            output='screen',
            parameters=[{'control_real': control_real, 'xarm_ip': xarm_ip}],
        ),
        Node(
            package='xarm_sys_ros2',
            executable='cam_pub_node',
            name='dual_cam_node',
            output='screen',
            parameters=[{'cam1_index': cam1_index, 'cam2_index': cam2_index}],
        ),
        Node(
            package='xarm_sys_ros2',
            executable='episode_recorder_node',
            name='episode_recorder_node',
            output='screen',
            parameters=[{
                'save_dir': save_dir,
                'manual_toggle_mode': manual_toggle_mode,
                'screen_recording_enabled': screen_recording_enabled,
                'save_format': save_format,
            }],
        ),
    ])
