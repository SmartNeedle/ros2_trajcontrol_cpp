"""Needle trajectory control: needle_tip_node, and the trajcontrol controller in the robot's controller manager.

Needs the robot (smart_template_cpp robot.launch.py with needle_type:=smartneedle), whose controller manager
runs the controller, and the needle shape (FBGS-ROS2-pipeline fbg_shape_pipeline.launch.py).

The controller is loaded inactive: the robot's position_controller keeps the joints until the insertion
needs them. 3D Slicer switches the two (or: ros2 control switch_controllers --deactivate position_controller
--activate trajcontrol). Stopping this launch gives the joints back to restore_controller (if trajcontrol
is active) and unloads the controller (see scripts/trajcontrol_loader.py).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def controller_loader(context, config):
    # As a float, so that insertion_step:=5 works too (the controller does not accept an integer)
    insertion_step = float(LaunchConfiguration("insertion_step").perform(context))
    initial_jacobian = LaunchConfiguration("initial_jacobian").perform(context)
    if not initial_jacobian or any(c.isspace() for c in initial_jacobian):
        raise ValueError(f"initial_jacobian {initial_jacobian!r}: give a name or a path without spaces")
    return [Node(
        package="trajcontrol_cpp",
        executable="trajcontrol_loader.py",
        name="trajcontrol_loader",
        output="screen",
        arguments=[
            "--controller-manager", LaunchConfiguration("controller_manager"),
            "--restore-controller", LaunchConfiguration("restore_controller"),
            # Passed to the controller_manager spawner
            "--param-file", config,
            # In one argument: as a separate one, "-p ..." would be taken for an option of the spawner
            f"--controller-ros-args=-p insertion_step:={insertion_step!r} -p initial_jacobian:={initial_jacobian}",
        ],
    )]


def generate_launch_description():
    config = os.path.join(get_package_share_directory("trajcontrol_cpp"), "config", "trajcontrol.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("insertion_step", default_value="5.0", description="Insertion step [mm]"),
        DeclareLaunchArgument("initial_jacobian", default_value="default",
                              description="Initial Jacobian of the MPC: default (recorded in a phantom with a needle "
                                          "that drifted), straight (a needle that goes straight), another "
                                          "config/jacobian_<name>.csv of this package, or a CSV file's path"),
        DeclareLaunchArgument("controller_manager", default_value="/controller_manager",
                              description="The robot's controller manager"),
        DeclareLaunchArgument("restore_controller", default_value="position_controller",
                              description="Controller that gets the joints back if trajcontrol stops while active"),
        Node(
            package="trajcontrol_cpp",
            executable="needle_tip_node",
            name="needle_tip",
            output="screen",
            parameters=[config],
        ),
        OpaqueFunction(function=controller_loader, kwargs={"config": config}),
    ])
