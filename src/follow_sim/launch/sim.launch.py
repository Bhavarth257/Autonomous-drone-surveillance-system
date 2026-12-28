"""
sim.launch.py — city_block scenario: Gazebo + PX4 SITL + bridges + target sim.

Runs on Ubuntu 24.04 / ROS 2 Jazzy and on Ubuntu 22.04 / ROS 2 Humble. Both
use Gazebo Harmonic; on Humble the ros_gz bridge must be a Harmonic build.

  ros2 launch follow_sim sim.launch.py [gui:=true] [teleop:=true] [keys:=true] [qgc:=false] [mission:=true]
                                      [camera:=true] [rviz:=true] [perception:=true]
                                      [core:=true] [px4_dir:=~/PX4-Autopilot]

The follow stack itself comes from follow_bringup's core.launch.py with
config/sim.yaml, exactly as on the drone. core:=false leaves it out, to run
it separately (e.g. follow_bringup hw.launch.py fcu:=none camera:=none).

Gazebo is started here with our world (drone pre-placed on the pad) and PX4
runs in standalone mode, attaching to model x500_follow_0. The world has no
world-level plugins, so Gazebo loads PX4's server.config.
"""
import glob
import os
import subprocess

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'follow_sim'

# Set by the VS Code snap; leak snap GTK/glibc modules into GUI apps
# (gz gui dies with a core20 libpthread symbol error).
SNAP_GUI_VARS = ('GTK_PATH', 'GTK_EXE_PREFIX', 'GTK_IM_MODULE_FILE', 'GDK_PIXBUF_MODULE_FILE',
                 'GDK_PIXBUF_MODULEDIR', 'GIO_MODULE_DIR', 'GSETTINGS_SCHEMA_DIR', 'LOCPATH')


def desnapped_env(extra):
    """Current environment minus snap GUI overrides, plus `extra`."""
    env = {k: v for k, v in os.environ.items() if k not in SNAP_GUI_VARS}
    for var in ('XDG_DATA_DIRS', 'XDG_CONFIG_DIRS'):
        orig = os.environ.get(f'{var}_VSCODE_SNAP_ORIG')
        if orig is not None:
            env[var] = orig
    env.update(extra)
    return env


def check_bridge_is_harmonic():
    """
    Refuse to start with a ros_gz_bridge built for Gazebo Fortress. It links
    ignition-transport11, which cannot talk to the Harmonic server: PX4 still
    flies (it uses XRCE-DDS), but cameras and the person's position never
    arrive and nothing says why. On Humble, ros-humble-ros-gz is the Fortress
    build; use ros-humble-ros-gzharmonic or build ros_gz with GZ_VERSION=harmonic.
    """
    exe = os.path.join(get_package_prefix('ros_gz_bridge'), 'lib', 'ros_gz_bridge', 'parameter_bridge')
    try:
        libs = subprocess.run(['ldd', exe], capture_output=True, text=True, timeout=10).stdout
    except (OSError, subprocess.SubprocessError):
        return  # cannot tell; don't block the launch
    if 'ignition-transport' in libs:
        raise RuntimeError(
            f'{exe} is built for Gazebo Fortress (links ignition-transport), but this simulation '
            'runs Gazebo Harmonic: no camera or person data would reach ROS. Source a Harmonic '
            'build of ros_gz first (e.g. ~/ros_gz_ws/install/setup.bash, built with '
            'GZ_VERSION=harmonic), or install ros-humble-ros-gzharmonic.')


def launch_setup(context):
    check_bridge_is_harmonic()
    share = get_package_share_directory(PKG)
    px4_dir = os.path.expanduser(LaunchConfiguration('px4_dir').perform(context))
    px4_build = os.path.join(px4_dir, 'build', 'px4_sitl_default')
    if not os.path.isfile(os.path.join(px4_build, 'bin', 'px4')):
        raise RuntimeError(f'PX4 SITL not built in {px4_build} (run: make px4_sitl)')

    with open(os.path.join(share, 'config', 'city_map.yaml')) as f:
        city = yaml.safe_load(f)
    world_name = city['world_name']
    world = os.path.join(share, 'worlds', f'{world_name}.sdf')
    origin = city['origin']

    resource_path = ':'.join(filter(None, [
        os.path.join(share, 'models'),
        os.path.join(px4_dir, 'Tools', 'simulation', 'gz', 'models'),
        os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
    ]))
    gz_env = {
        'GZ_SIM_RESOURCE_PATH': resource_path,
        'GZ_SIM_SYSTEM_PLUGIN_PATH': ':'.join(filter(None, [
            os.path.join(px4_build, 'src', 'modules', 'simulation', 'gz_plugins'),
            os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')])),
        'GZ_SIM_SERVER_CONFIG_PATH': os.path.join(
            px4_dir, 'src', 'modules', 'simulation', 'gz_bridge', 'server.config'),
        # Keep gz-transport on loopback. Otherwise it binds to whatever NIC it
        # picks at start (here docker0, which overlaps the Wi-Fi subnet) and
        # all gz<->bridge<->PX4 traffic dies when that network changes.
        'GZ_IP': '127.0.0.1',
    }
    env = [SetEnvironmentVariable(k, v) for k, v in gz_env.items()]

    gz_server = ExecuteProcess(
        cmd=['gz', 'sim', '-r', '-s', '-v', '2', world],
        output='screen', name='gz_server')
    # Gazebo Fortress and Harmonic GUIs share one Qt QML disk cache
    # (~/.cache/Gazebo/Gazebo GUI/qmlcache) under the same qrc:/qml/Main.qml
    # key. Where both are installed (common on Ubuntu 22.04 / Humble) Harmonic
    # can load Fortress's compiled Main.qml and segfault ("IgnSnackBar is not a
    # type"). Compiling the QML fresh costs about a second at start-up.
    gz_gui = ExecuteProcess(
        cmd=['gz', 'sim', '-g', '-v', '1'],
        env=desnapped_env({**gz_env, 'QML_DISABLE_DISK_CACHE': '1'}),
        output='screen', name='gz_gui',
        condition=IfCondition(LaunchConfiguration('gui')))

    px4 = ExecuteProcess(
        cmd=[os.path.join(px4_build, 'bin', 'px4')],
        cwd=px4_dir,
        additional_env={
            'PX4_SYS_AUTOSTART': '4019',          # gz_x500_gimbal airframe (gimbal manager params)
            'PX4_GZ_STANDALONE': '1',
            'PX4_GZ_WORLD': world_name,
            'PX4_GZ_MODEL_NAME': 'x500_follow_0',
            'PX4_HOME_LAT': str(origin['lat_deg']),
            'PX4_HOME_LON': str(origin['lon_deg']),
            'PX4_HOME_ALT': str(origin['alt_m']),
        },
        output='screen', name='px4_sitl')

    # The ROS 2 stack is the ground station: don't require a MAVLink GCS to
    # arm (x500 airframe defaults NAV_DLL_ACT=2). Offboard-link loss is still
    # caught by COM_OF_LOSS_T. Set at runtime because rcS's PX4_PARAM_* env
    # override does not take effect in this setup.
    # If the offboard link dies PX4 flies home by itself: it must clear every
    # building (PX4's default return altitude here is below the tallest ones)
    # and must not fall back to a pilot-flown mode, as there is no pilot.
    rtl_alt = max(b['h'] for b in city['buildings']) + 6.0
    px4_settings = [('RTL_RETURN_ALT', rtl_alt), ('COM_OBL_RC_ACT', 3)]
    # PX4 saves the magnetometer bias its EKF learned at every disarm. A
    # simulated magnetometer has no real offset, so over many flights this only
    # piles up error until the EKF refuses to initialise.
    px4_settings += [(f'CAL_MAG{i}_{axis}OFF', 0) for i in range(4) for axis in 'XYZ']
    px4_params = ExecuteProcess(
        cmd=['bash', '-c',
             'for i in $(seq 1 60); do ./bin/px4-param set NAV_DLL_ACT 0 && break; sleep 1; done; '
             + ' '.join(f'./bin/px4-param set {k} {v};' for k, v in px4_settings)],
        cwd=px4_build, output='screen', name='px4_params')

    agent = ExecuteProcess(
        cmd=['MicroXRCEAgent', 'udp4', '-p', '8888'],
        output='screen', name='microxrce_agent')

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge',
        parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml')}],
        output='screen')

    # Kinematic distractors: cmd_vel in, ground-truth odometry out (same names
    # on both sides).
    walker_topics = []
    for w in city.get('walkers', []):
        walker_topics += [f"/model/{w['name']}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
                          f"/model/{w['name']}/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry"]
    walker_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='gz_walker_bridge',
        arguments=walker_topics, output='screen')
    walker_driver = Node(
        package=PKG, executable='pedestrian_driver', name='pedestrian_driver',
        parameters=[{'city_map': os.path.join(share, 'config', 'city_map.yaml')}],
        output='screen')

    gps_sim = Node(
        package=PKG, executable='target_gps_sim', name='target_gps_sim',
        parameters=[{
            'origin_lat_deg': origin['lat_deg'],
            'origin_lon_deg': origin['lon_deg'],
            'origin_alt_m': origin['alt_m'],
            'home_x': city['pad']['x'],
            'home_y': city['pad']['y'],
        }],
        output='screen')

    # Dashboard's "add obstacle" buttons. The mission manager is not told about
    # these: it has to find them with the depth camera.
    obstacle_spawner = Node(
        package=PKG, executable='obstacle_spawner', name='obstacle_spawner',
        parameters=[{'city_map': os.path.join(share, 'config', 'city_map.yaml')}],
        output='screen')

    # The follow stack: the same launch file and nodes as on the drone.
    # perception:=false flies on simulator ground truth (for testing planning).
    use_perception = LaunchConfiguration('perception').perform(context).lower() == 'true'
    core = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('follow_bringup'), 'launch', 'core.launch.py')),
        launch_arguments={
            'params_file': os.path.join(get_package_share_directory('follow_bringup'), 'config', 'sim.yaml'),
            'perception': LaunchConfiguration('perception').perform(context),
            'mission': LaunchConfiguration('mission').perform(context),
            'dashboard': LaunchConfiguration('dashboard').perform(context),
            'dashboard_port': LaunchConfiguration('dashboard_port').perform(context),
            'city_map': os.path.join(share, 'config', 'city_map.yaml'),
            'camera_image': '/follow/tracking_cam/image',
        }.items(),
        condition=IfCondition(LaunchConfiguration('core')))

    ws_setup = os.path.join(os.path.dirname(get_package_prefix(PKG)), 'setup.bash')
    # Whichever ROS this was launched from: humble on Ubuntu 22.04, jazzy on 24.04.
    ros_setup = f"/opt/ros/{os.environ.get('ROS_DISTRO', 'jazzy')}/setup.bash"
    teleop = ExecuteProcess(
        cmd=['gnome-terminal', '--title=Target human teleop', '--', 'bash', '-c',
             f'source {ros_setup}; source {ws_setup}; '
             'ros2 run follow_sim human_teleop'],
        env=desnapped_env({}),
        name='teleop_terminal',
        condition=IfCondition(LaunchConfiguration('teleop')))

    # Fly the drone from the keyboard (follow_teleop, a small X11 window)
    key_flight = ExecuteProcess(
        cmd=['ros2', 'run', 'follow_teleop', 'key_flight'],
        env=desnapped_env({}),
        name='key_flight',
        condition=IfCondition(LaunchConfiguration('keys')))

    # Live view of the gimbal camera (rqt is a Qt app: strip the snap vars too)
    camera_view = ExecuteProcess(
        cmd=['ros2', 'run', 'rqt_image_view', 'rqt_image_view',
             '/perception/debug_image' if use_perception else '/follow/tracking_cam/image'],
        env=desnapped_env({}),
        name='camera_view',
        condition=IfCondition(LaunchConfiguration('camera')))

    # Live depth camera in RViz: the image (near is dark, far is bright, up to
    # the 12 m clip) and a 3D point cloud built from it.
    depth_cloud = Node(
        package=PKG, executable='depth_cloud', name='depth_cloud', output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')))
    depth_view = ExecuteProcess(
        cmd=['rviz2', '-d', os.path.join(share, 'config', 'depth_view.rviz')],
        env=desnapped_env({}),
        name='depth_view',
        condition=IfCondition(LaunchConfiguration('rviz')))

    qgc_images = sorted(glob.glob(os.path.expanduser('~/QGroundControl*.AppImage')))
    qgc = ExecuteProcess(
        cmd=[qgc_images[0] if qgc_images else 'QGroundControl'],
        env=desnapped_env({}),
        name='qgc', condition=IfCondition(LaunchConfiguration('qgc')))

    return env + [
        gz_server, gz_gui, agent, bridge, gps_sim, walker_bridge, walker_driver, obstacle_spawner,
        # PX4 polls for the world itself; the delay just keeps logs readable.
        TimerAction(period=3.0, actions=[px4]),
        TimerAction(period=6.0, actions=[px4_params]),
        TimerAction(period=5.0, actions=[core, teleop, key_flight, camera_view, depth_cloud, depth_view, qgc]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Start Gazebo GUI'),
        DeclareLaunchArgument('teleop', default_value='true',
                              description='Open a terminal with the human keyboard teleop'),
        DeclareLaunchArgument('keys', default_value='true',
                              description='Open the window that flies the drone from the keyboard'),
        DeclareLaunchArgument('qgc', default_value='false', description='Start QGroundControl'),
        DeclareLaunchArgument('mission', default_value='true', description='Start mission_manager'),
        DeclareLaunchArgument('perception', default_value='true',
                              description='Find the target with the camera (false: ground truth)'),
        DeclareLaunchArgument('dashboard', default_value='true',
                              description='Serve the web dashboard on localhost'),
        DeclareLaunchArgument('dashboard_port', default_value='8080'),
        DeclareLaunchArgument('camera', default_value='true',
                              description='Open a live view of the drone camera'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Show the live depth image and 3D point cloud in RViz'),
        DeclareLaunchArgument('core', default_value='true',
                              description='Start the follow stack (follow_bringup core.launch.py)'),
        DeclareLaunchArgument('px4_dir', default_value='~/PX4-Autopilot'),
        OpaqueFunction(function=launch_setup),
    ])
