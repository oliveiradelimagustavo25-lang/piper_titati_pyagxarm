"""Standalone PiPER bringup; do not open hardware by default."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def select_nodes(context):
    package = 'piper_titati'
    params = LaunchConfiguration('params_file')
    def flag(name):
        return IfCondition(LaunchConfiguration(name)).evaluate(context)

    hardware = flag('start_hardware')
    teleop = flag('enable_teleop')
    observer = flag('start_observer')
    auto_enable = flag('auto_enable_on_mode')
    if observer and (hardware or teleop or auto_enable):
        raise ValueError('start_observer:=true requires start_hardware, enable_teleop, '
                         'and auto_enable_on_mode to be false.')
    if hardware != teleop:
        raise ValueError('start_hardware and enable_teleop must both be true for hardware teleop '
                         'or both be false.')
    if auto_enable and not hardware:
        raise ValueError('auto_enable_on_mode:=true requires start_hardware:=true and enable_teleop:=true.')
    if observer:
        return [Node(package=package, executable='piper_can_observer', output='screen',
                     parameters=[params])]
    if not hardware:
        return []
    return [
        Node(package=package, executable='piper_end_pose_node', output='screen',
             parameters=[params, {
                 'control_enabled': True,
                 'auto_enable_on_mode': auto_enable,
                 'control_backend': LaunchConfiguration('control_backend'),
                 'move_j_planner': LaunchConfiguration('move_j_planner'),
                 'speed_percent': LaunchConfiguration('speed_percent'),
                 'enable_timeout': LaunchConfiguration('enable_timeout'),
             }]),
        Node(package=package, executable='piper_joy_pose_node', output='screen',
             parameters=[params, {'enabled': True}]),
    ]


def generate_launch_description():
    package = 'piper_titati'
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution([
            FindPackageShare(package), 'config', 'teleop.yaml',
        ])),
        DeclareLaunchArgument('start_hardware', default_value='false',
                              description='Open CAN and start the PiPER interface (not read-only).'),
        DeclareLaunchArgument('enable_teleop', default_value='false',
                              description='Explicit permission for the hardware teleop path.'),
        DeclareLaunchArgument('start_observer', default_value='false',
                              description='Start only the passive CAN feedback monitor.'),
        DeclareLaunchArgument('auto_enable_on_mode', default_value='false',
                              description='Permit the interface to auto-enable on arm mode entry.'),
        DeclareLaunchArgument('control_backend', default_value='mit',
                              description='Control backend: mit (default), move_j, or move_p.'),
        DeclareLaunchArgument('move_j_planner', default_value='direct',
                              description='MOVE_J planner: direct, ruckig_velocity, or ruckig_position.'),
        DeclareLaunchArgument('speed_percent', default_value='80',
                              description='Controller speed percentage (0-100).'),
        DeclareLaunchArgument('enable_timeout', default_value='15.0',
                              description='Seconds to wait for feedback/readiness.'),
        OpaqueFunction(function=select_nodes),
    ])
