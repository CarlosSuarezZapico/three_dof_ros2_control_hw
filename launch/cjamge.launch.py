from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathSubstitution

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot_description = {
        "robot_description": Command(
            [
                "xacro",
                " ",
                PathSubstitution(FindPackageShare("three_dof_ros2_control_hw"))
                / "urdf"
                / "3dof.urdf.xacro",
            ]
        )
    }

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "gui",
                default_value="true",
                description="Start RViz2 automatically with this launch file.",
            ),

            # ros2_control_node (controller manager) MUST receive robot_description
            Node(
                package="controller_manager",
                executable="ros2_control_node",
                parameters=[
                    robot_description,
                    PathSubstitution(FindPackageShare("three_dof_ros2_control_hw"))
                    / "config"
                    / "three_dof_hw_config.yaml",
                ],
                output="both",
            ),

            # robot_state_publisher gets the same robot_description
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                output="both",
                parameters=[robot_description],
            ),

            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="log",
                arguments=[
                    "-d",
                    PathSubstitution(FindPackageShare("three_dof_ros2_control_hw"))
                    / "rviz/3dof.rviz",
                ],
                condition=IfCondition(LaunchConfiguration("gui")),
            ),

            # Spawn controllers
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
                output="screen",
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["effort_controller", "--controller-manager", "/controller_manager"],
                output="screen",
            ),
        ]
    )
