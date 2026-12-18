"""Preview any Sensing camera description in RViz2 with robot_state_publisher."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare("sensing_camera_description")

    model_arg = DeclareLaunchArgument(
        "model",
        default_value="sg2_ox03cc_5200_g2f_h60fa",
        description="Camera model slug (e.g. sg2_ox03cc_5200_g2f_h60fa, s56c)",
    )
    name_arg = DeclareLaunchArgument(
        "name",
        default_value=LaunchConfiguration("model"),
        description="TF frame prefix for the camera",
    )
    use_rviz_arg = DeclareLaunchArgument(
        "rviz",
        default_value="true",
        description="Launch RViz2 for visual and TF inspection",
    )

    xacro_file = PathJoinSubstitution([
        pkg_share, "urdf", [LaunchConfiguration("model"), ".urdf.xacro"]
    ])
    robot_description = ParameterValue(
        Command([
            FindExecutable(name="xacro"), " ", xacro_file,
            " name:=", LaunchConfiguration("name"),
        ]),
        value_type=str,
    )

    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        parameters=[{"robot_description": robot_description}],
    )

    rviz_config = PathJoinSubstitution([pkg_share, "rviz", "view_camera.rviz"])
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    return LaunchDescription([model_arg, name_arg, use_rviz_arg, rsp_node, rviz_node])
