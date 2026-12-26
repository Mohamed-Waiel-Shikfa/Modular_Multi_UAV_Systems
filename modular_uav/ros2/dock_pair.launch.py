"""Start the simulator and the example node that docks two modules. Run it from the repository root (docs/ros2.md):

    ros2 launch modular_uav/ros2/dock_pair.launch.py
    ros2 launch modular_uav/ros2/dock_pair.launch.py flags:="--realism ideal --ros2_lockstep false"

It ends when the flight does; the log shows the simulator's self-checks and exit code.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # One string for the shell, so that `flags` can hold several words
    simulator = ExecuteProcess(
        cmd=["python simulate.py --scenario scenarios/box/pair.yaml --task ros2 ", LaunchConfiguration("flags")],
        shell=True, name="simulator", output="screen", additional_env={"PYTHONUNBUFFERED": "1"})
    node = ExecuteProcess(
        cmd=["python", "-m", "modular_uav.ros2.dock_pair", "--ros-args", "-p", "use_sim_time:=true"],
        name="dock_pair", output="screen")
    return LaunchDescription([
        DeclareLaunchArgument("flags", default_value="", description="more flags for simulate.py"),
        simulator, node,
        RegisterEventHandler(OnProcessExit(target_action=simulator, on_exit=[EmitEvent(event=Shutdown())]))])
