"""ros2 launch gnss_sim_ros gnss_sim.launch.py config:=<yaml> scene:=<npz> [pose_source:=tf|pose]"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [DeclareLaunchArgument('config', default_value=''),
            DeclareLaunchArgument('scene', default_value=''),
            DeclareLaunchArgument('pose_source', default_value='tf'),
            DeclareLaunchArgument('scene_frame', default_value='world'),
            DeclareLaunchArgument('antenna_frame', default_value='gps_link'),
            DeclareLaunchArgument('time_offset_s', default_value='0.0'),
            DeclareLaunchArgument('use_sim_time', default_value='false')]
    node = Node(package='gnss_sim_ros', executable='gnss_sim_node', name='gnss_sim', output='screen',
                parameters=[{k: LaunchConfiguration(k) for k in ('config', 'scene', 'pose_source', 'scene_frame',
                                                                  'antenna_frame', 'use_sim_time')},
                            {'time_offset_s': LaunchConfiguration('time_offset_s')}])
    return LaunchDescription(args + [node])
