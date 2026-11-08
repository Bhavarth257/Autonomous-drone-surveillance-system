import os
import glob
import subprocess
import signal
import atexit

from launch import LaunchDescription
from launch.actions import ExecuteProcess, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit

# Global variable to store the QGC process handle
qgc_process = None

def launch_qgc(context, *args, **kwargs):
    global qgc_process
    home_dir = os.path.expanduser('~')
    # Search for any AppImage starting with "QGroundControl" in the home directory.
    qgc_app_images = sorted(glob.glob(os.path.join(home_dir, "QGroundControl*.AppImage")))
    if not qgc_app_images:
        raise RuntimeError("No QGroundControl AppImage found in the directory")
    
    # Use the first matching AppImage
    qgc_app_path = qgc_app_images[0]
    
    # Prepare the environment (if QGC supports these options)
    env = os.environ.copy()
    env["QGC_DISABLE_EXIT_CONFIRMATION"] = "1"
    
    # Launch QGC in a new process group. Using os.setsid in preexec_fn ensures that
    # QGC and all of its child processes are in the same process group.
    qgc_process = subprocess.Popen(
        [qgc_app_path, "--no-exit-confirmation"],
        env=env,
        preexec_fn=os.setsid  # Create a new session for QGC
    )
    
    # Register an atexit callback to kill the entire process group if QGC is still running.
    atexit.register(lambda: os.killpg(os.getpgid(qgc_process.pid), signal.SIGKILL)
                    if qgc_process.poll() is None else None)
    
    return []  # OpaqueFunction requires a list.

def shutdown_qgc(event, context):
    global qgc_process
    if qgc_process is not None and qgc_process.poll() is None:
        print("Shutting down QGroundControl and its process group immediately...")
        # Kill the entire process group that QGC belongs to.
        os.killpg(os.getpgid(qgc_process.pid), signal.SIGKILL)

def generate_launch_description():
    home_dir = os.path.expanduser('~')
    px4_autopilot_path = os.path.join(home_dir, "PX4-Autopilot")
    if not os.path.exists(px4_autopilot_path):
        raise RuntimeError(f"PX4-Autopilot directory not found in {home_dir}. Please clone or set up PX4-Autopilot.")
    
    # Launch QGroundControl using our custom OpaqueFunction.
    qgc_action = OpaqueFunction(function=launch_qgc)

    # Start the uXRCE Middleware.
    microxrce_agent = ExecuteProcess(
        cmd=["MicroXRCEAgent", "udp4", "-p", "8888"],
        output="screen",
        name="microxrce_agent"
    )

    # Start PX4 SITL.
    px4_sitl = ExecuteProcess(
        cmd=["make", "px4_sitl", "gz_x500_depth"],
        cwd=px4_autopilot_path,
        output="screen",
        name="px4_sitl"
    )

    # Run the control node (from control_layer).
    control_node = ExecuteProcess(
        cmd=["ros2", "run", "control_node", "control_node"],
        output="screen",
        name="control_node"
    )

    # Run the command node (handles arm/disarm/offboard/land).
    command_node = ExecuteProcess(
        cmd=["ros2", "run", "control_node", "command_node"],
        output="screen",
        name="command_node"
    )

    # Register an event handler to shutdown QGC (and its process group) when PX4 SITL exits.
    kill_qgc_handler = RegisterEventHandler(
        OnProcessExit(
            target_action=px4_sitl,
            on_exit=[OpaqueFunction(function=shutdown_qgc)]
        )
    )

    return LaunchDescription([
        qgc_action,
        microxrce_agent,
        px4_sitl,
        LogInfo(msg="PX4 SITL simulation launched successfully."),
        control_node,
        command_node,
        kill_qgc_handler,
    ])