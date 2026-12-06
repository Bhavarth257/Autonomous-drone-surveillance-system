"""
core.launch.py — the follow stack itself, identical in simulation and on the drone.

The stack talks to the world through topics only:
  PX4 (uXRCE-DDS)   /fmu/out/*, /fmu/in/*
  gimbal camera     colour image, depth image aligned to it, camera_info
                    (topic names come from the params file)
  target's phone    /target/gps  sensor_msgs/NavSatFix
follow_sim's sim.launch.py provides them from Gazebo and PX4 SITL;
hw.launch.py from the Pixhawk and the RealSense. Both include this file.

  ros2 launch follow_bringup core.launch.py params_file:=<yaml>
      [perception:=true] [mission:=true] [dashboard:=true]
      [dashboard_host:=127.0.0.1] [dashboard_port:=8080] [city_map:=<yaml>]
      [camera_image:=<topic>] [perception_python:=~/.venvs/follow_perception/bin/python]

perception:=false follows /target/ground_truth instead, which only the
simulator publishes. city_map is optional: without one, obstacles come from
the depth camera alone.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    params = os.path.expanduser(arg('params_file'))
    if not os.path.isfile(params):
        raise RuntimeError(f'params_file not found: {params}')
    city_map = os.path.expanduser(arg('city_map'))
    use_perception = arg('perception').lower() == 'true'

    python = os.path.expanduser(arg('perception_python'))
    if use_perception and not os.path.isfile(python):
        raise RuntimeError(f'perception Python not found: {python} (run tools/setup_perception.sh, '
                           'or launch with perception:=false)')
    perception = ExecuteProcess(
        cmd=[python, '-m', 'follow_perception.perception_node', '--ros-args', '--params-file', params],
        output='screen', name='perception',
        condition=IfCondition(LaunchConfiguration('perception')))

    mission = Node(
        package='follow_mission', executable='mission_manager', name='mission_manager',
        parameters=[params, {
            'city_map': city_map,
            'target_topic': '/target/estimate' if use_perception else '/target/ground_truth',
        }],
        output='screen', condition=IfCondition(LaunchConfiguration('mission')))

    dashboard = Node(
        package='follow_dashboard', executable='dashboard_node', name='dashboard_node',
        parameters=[params, {
            'host': arg('dashboard_host'),
            'port': int(arg('dashboard_port')),
            'city_map': city_map,
            'image_topic': '/perception/debug_image' if use_perception else arg('camera_image'),
        }],
        output='screen', condition=IfCondition(LaunchConfiguration('dashboard')))

    control = Node(package='control_node', executable='control_node', parameters=[params], output='screen')
    command = Node(package='control_node', executable='command_node', parameters=[params], output='screen')

    return [control, command, perception, mission, dashboard]


def generate_launch_description():
    default_params = os.path.join(get_package_share_directory('follow_bringup'), 'config', 'sim.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='Parameters for every node (config/sim.yaml or config/hw.yaml)'),
        DeclareLaunchArgument('perception', default_value='true',
                              description='Find the target with the camera (false: simulator ground truth)'),
        DeclareLaunchArgument('mission', default_value='true', description='Start mission_manager'),
        DeclareLaunchArgument('dashboard', default_value='true', description='Serve the web dashboard'),
        DeclareLaunchArgument('dashboard_host', default_value='127.0.0.1',
                              description='Address to serve on; it has no login, keep it local'),
        DeclareLaunchArgument('dashboard_port', default_value='8080'),
        DeclareLaunchArgument('city_map', default_value='',
                              description='Known buildings (follow_sim city_map.yaml format); empty for none'),
        DeclareLaunchArgument('camera_image', default_value='/follow/tracking_cam/image',
                              description='Raw camera image for the dashboard when perception is off'),
        DeclareLaunchArgument('perception_python',
                              default_value='~/.venvs/follow_perception/bin/python',
                              description='Python with torch and ultralytics, for the perception node'),
        OpaqueFunction(function=launch_setup),
    ])
