from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command
from launch_ros.parameter_descriptions import ParameterValue
from launch.actions import DeclareLaunchArgument
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():

    robot_description = ParameterValue(
        Command([
            "xacro ",
            PathJoinSubstitution([
                FindPackageShare("three_dof_ros2_control_hw"),
                "urdf",
                "3dof.ros2_control.xacro"
            ])
        ]),
        value_type=str
    )

    controller_config = PathJoinSubstitution([
        FindPackageShare("three_dof_ros2_control_hw"),
        "config",
        "three_dof_hw_config.yaml"
    ])

    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, controller_config],
        output="screen",
    )

    return LaunchDescription([ros2_control_node])
