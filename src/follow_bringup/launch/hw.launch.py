"""
hw.launch.py — the follow stack on the real drone (Jetson companion computer).

Starts the uXRCE-DDS agent on the Pixhawk's TELEM2 UART, the RealSense on the
gimbal (colour plus depth aligned to it), and core.launch.py. Nothing here
changes PX4 parameters: set them once, see follow_bringup/README.md.

  ros2 launch follow_bringup hw.launch.py
      [fcu:=serial] [fcu_device:=/dev/ttyTHS1] [fcu_baud:=921600]
      [camera:=realsense] [params_file:=<yaml>] [perception:=true]
      [mission:=true] [dashboard:=true] [dashboard_port:=8080] [city_map:=<yaml>]

Bench test against PX4 SITL instead of a Pixhawk (no props, nothing flies):
run `ros2 launch follow_sim sim.launch.py core:=false`, then
  ros2 launch follow_bringup hw.launch.py fcu:=none camera:=none params_file:=<follow_bringup>/config/sim.yaml
"""
import os
import shutil

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'follow_bringup'

# RealSense: 15 fps like the simulator; depth aligned to colour so both use
# the colour camera_info. Both spellings of the profile parameters, since
# realsense-ros renamed them (4.54: *_profile); the node ignores the other.
REALSENSE_PARAMS = {
    'enable_color': True,
    'enable_depth': True,
    'enable_infra1': False,
    'enable_infra2': False,
    'enable_gyro': False,
    'enable_accel': False,
    'align_depth.enable': True,
    'pointcloud.enable': False,
    'rgb_camera.color_profile': '1280,720,15',
    'rgb_camera.profile': '1280,720,15',
    'depth_module.depth_profile': '848,480,15',
    'depth_module.profile': '848,480,15',
    'rgb_camera.color_format': 'RGB8',
}


def launch_setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    actions = []

    fcu = arg('fcu')
    if fcu == 'serial':
        device, baud = arg('fcu_device'), arg('fcu_baud')
        if shutil.which('MicroXRCEAgent') is None:
            raise RuntimeError('MicroXRCEAgent not on PATH: build Micro-XRCE-DDS-Agent v2.4.3 (see '
                               'follow_bringup/README.md)')
        if not os.path.exists(device):
            raise RuntimeError(f'{device} does not exist: check the UART wiring and the device name '
                               '(ls /dev/ttyTHS* /dev/ttyACM* /dev/ttyUSB*)')
        if not os.access(device, os.R_OK | os.W_OK):
            raise RuntimeError(f'no access to {device}: sudo usermod -aG dialout $USER, then log in again; '
                               'on a Jetson also disable the serial console on that port')
        actions.append(ExecuteProcess(
            cmd=['MicroXRCEAgent', 'serial', '--dev', device, '-b', baud],
            output='screen', name='microxrce_agent'))
    elif fcu == 'udp':
        actions.append(ExecuteProcess(
            cmd=['MicroXRCEAgent', 'udp4', '-p', arg('fcu_udp_port')],
            output='screen', name='microxrce_agent'))
    elif fcu != 'none':
        raise RuntimeError(f'fcu:={fcu}: use serial, udp or none')

    camera = arg('camera')
    if camera == 'realsense':
        try:
            get_package_share_directory('realsense2_camera')
        except PackageNotFoundError:
            raise RuntimeError('realsense2_camera not installed: sudo apt install ros-humble-realsense2-camera '
                               '(or launch with camera:=none)') from None
        actions.append(Node(
            package='realsense2_camera', executable='realsense2_camera_node',
            namespace='follow', name='rs', parameters=[REALSENSE_PARAMS], output='screen'))
    elif camera != 'none':
        raise RuntimeError(f'camera:={camera}: use realsense or none')

    core_args = {k: arg(k) for k in ('params_file', 'perception', 'mission', 'dashboard', 'dashboard_host',
                                      'dashboard_port', 'city_map', 'perception_python')}
    core_args['camera_image'] = '/follow/rs/color/image_raw'
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(PKG), 'launch', 'core.launch.py')),
        launch_arguments=core_args.items()))
    return actions


def generate_launch_description():
    share = get_package_share_directory(PKG)
    return LaunchDescription([
        DeclareLaunchArgument('fcu', default_value='serial',
                              description='Link to PX4: serial (Pixhawk UART), udp (PX4 SITL), or none'),
        DeclareLaunchArgument('fcu_device', default_value='/dev/ttyTHS1',
                              description='Jetson UART wired to the Pixhawk TELEM2'),
        DeclareLaunchArgument('fcu_baud', default_value='921600', description='Must match SER_TEL2_BAUD'),
        DeclareLaunchArgument('fcu_udp_port', default_value='8888'),
        DeclareLaunchArgument('camera', default_value='realsense',
                              description='realsense, or none when the camera topics come from elsewhere'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(share, 'config', 'hw.yaml')),
        DeclareLaunchArgument('perception', default_value='true'),
        DeclareLaunchArgument('mission', default_value='true'),
        DeclareLaunchArgument('dashboard', default_value='true'),
        DeclareLaunchArgument('dashboard_host', default_value='127.0.0.1',
                              description='No login: keep it local and use ssh -L 8080:localhost:8080'),
        DeclareLaunchArgument('dashboard_port', default_value='8080'),
        DeclareLaunchArgument('city_map', default_value='',
                              description='Known buildings, if surveyed; empty: depth camera only'),
        DeclareLaunchArgument('perception_python', default_value='~/.venvs/follow_perception/bin/python'),
        OpaqueFunction(function=launch_setup),
    ])
