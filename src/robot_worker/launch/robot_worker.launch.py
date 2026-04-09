import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess


def generate_launch_description():
    isaac_python = "/home/smartubuntu4/isaacsim/python.sh"
    standalone_script = "/home/smartubuntu4/robot_worker_ws/src/robot_worker/robot_worker/start_isaac_and_load_LBF.py"

    if not os.path.exists(isaac_python):
        raise FileNotFoundError(f"Isaac Sim python.sh not found: {isaac_python}")

    if not os.path.exists(standalone_script):
        raise FileNotFoundError(f"Standalone script not found: {standalone_script}")

    return LaunchDescription([
        ExecuteProcess(
            cmd=[isaac_python, standalone_script],
            output="screen"
        )
    ])