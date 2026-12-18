"""Simulated ZED-F9P + RTK corrections around the robot's own driver launch.

  ros2 launch gnss_sim_ros rtk_sim.launch.py config:=<repo>/config/urjc.yaml scene:=<repo>/data/urjc/urjc_scene_v2.npz \
      link:=internet|radio|none corrections:=ntrip|radio|off robot_launch:=true use_sim_time:=true

Nodes:
  ublox_emulator   pseudo serial port /tmp/ttyGNSS_SIM (device_link), antenna pose from TF (antenna_frame)
  ntrip_caster     simulated base + NTRIP caster on port 2101 /SIM_RTCM3 + ~/rtcm topic. The base position, the
                   base quality and the link parameters come from the configuration (corrections.*: a YAML of
                   gnss_sim_tools.webconfig); base_lat:= base_lon:= base_h:= override the position
  ntrip_client     the robot's client (corrections:=ntrip) -> /ntrip_client/rtcm
  correction_link  /ntrip_client/rtcm (ntrip) or /ntrip_caster/rtcm (radio) -> /rtcm (the driver's input)
  robot driver     robot_bringup ardusimple.launch.py device:=/tmp/ttyGNSS_SIM (robot_launch:=true)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition, LaunchConfigurationEquals, LaunchConfigurationNotEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch.substitutions import PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    args = dict(config='', scene='', device_link='/tmp/ttyGNSS_SIM', scene_frame='world', antenna_frame='robot_gps_link',
                robot_id='robot', use_sim_time='false', time_offset_s='0.0', corrections='ntrip', link='internet',
                robot_launch='true', robot_delay_s='10.0', client_delay_s='6.0', base_lat='', base_lon='', base_h='', port='2101')
    decl = [DeclareLaunchArgument(k, default_value=v) for k, v in args.items()]
    common = {'use_sim_time': LC('use_sim_time'), 'config': LC('config')}
    return LaunchDescription(decl + [OpaqueFunction(function=_nodes, args=[common])])


def _nodes(context, common):
    # base_lat / base_lon / base_h: empty (default) = the base of the configuration (corrections.base, e.g. written by
    # gnss_sim_tools.webconfig; config.py: ~600 m north of URJC building 3); a value overrides it
    base = {k: float(LC(k).perform(context)) for k in ('base_lat', 'base_lon', 'base_h') if LC(k).perform(context) != ''}
    emu = Node(package='gnss_sim_ros', executable='ublox_emulator', name='ublox_emulator', output='screen',
               parameters=[common, {'scene': LC('scene'), 'device_link': LC('device_link'),
                                    'scene_frame': LC('scene_frame'), 'antenna_frame': LC('antenna_frame'),
                                    'time_offset_s': LC('time_offset_s')}])
    caster = Node(package='gnss_sim_ros', executable='ntrip_caster', name='ntrip_caster', output='screen',
                  condition=LaunchConfigurationNotEquals('corrections', 'off'),
                  parameters=[common, base, {'port': LC('port'), 'time_offset_s': LC('time_offset_s')}])
    client = Node(package='ntrip_client', executable='ntrip_ros.py', name='ntrip_client_node', namespace='ntrip_client',
                  output='screen', condition=LaunchConfigurationEquals('corrections', 'ntrip'),
                  parameters=[{'host': '127.0.0.1', 'port': LC('port'), 'mountpoint': 'SIM_RTCM3',
                               'authenticate': False, 'rtcm_message_package': 'rtcm_msgs', 'ntrip_version': 'None',
                               'ssl': False, 'cert': 'None', 'key': 'None', 'ca_cert': 'None',
                               'rtcm_frame_id': 'odom', 'nmea_max_length': 128, 'nmea_min_length': 3,
                               'reconnect_attempt_max': 100, 'reconnect_attempt_wait_seconds': 2,
                               'rtcm_timeout_seconds': 4, 'use_sim_time': LC('use_sim_time')}])
    link = Node(package='gnss_sim_ros', executable='correction_link', name='correction_link', output='screen',
                condition=LaunchConfigurationNotEquals('corrections', 'off'),
                parameters=[common, base, {'mode': LC('link'), 'scene': LC('scene'), 'scene_frame': LC('scene_frame'),
                                           'antenna_frame': LC('antenna_frame'),
                                           'input_topic': PythonExpression(["'/ntrip_client/rtcm' if '", LC('corrections'),
                                                                      "' == 'ntrip' else '/ntrip_caster/rtcm'"])}])
    # the robot's ntrip_client exits if the caster is not listening yet: start it after the caster
    nodes = [emu, caster, TimerAction(period=LC('client_delay_s'), actions=[client]), link]
    try:
        share = get_package_share_directory('robot_bringup')
        # delayed: the emulator must have created the serial port (it loads the scene first)
        nodes.append(TimerAction(period=LC('robot_delay_s'), actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'sensors', 'gps', 'ardusimple.launch.py')),
            launch_arguments={'device': LC('device_link'), 'robot_id': LC('robot_id')}.items(),
            condition=IfCondition(LC('robot_launch')))]))
    except Exception:  # noqa: BLE001  (robot_bringup not built: run the driver yourself)
        pass
    return nodes
