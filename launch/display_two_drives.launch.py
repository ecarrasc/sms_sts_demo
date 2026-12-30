from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare("sms_sts_demo")
    model = LaunchConfiguration("model")
    rviz_config = LaunchConfiguration("rviz_config")
    use_gui = LaunchConfiguration("use_gui")
    hardware = LaunchConfiguration("use_hardware")

    robot_description = {
        "robot_description": ParameterValue(
            Command(["xacro ", model]),
            value_type=str,
        )
    }

    return LaunchDescription([
        DeclareLaunchArgument(
            "model",
            default_value=PathJoinSubstitution([
                package_share, "urdf", "two_joint_servo.urdf.xacro"
            ]),
        ),
        DeclareLaunchArgument(
            "rviz_config",
            default_value=PathJoinSubstitution([
                package_share, "rviz", "sms_sts_2.rviz"
            ]),
        ),
        DeclareLaunchArgument(
            "use_gui",
            default_value="true",
            description="Start joint_state_publisher_gui for both drive joints.",
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[robot_description],
        ),
        DeclareLaunchArgument("use_hardware", default_value="false"),
        DeclareLaunchArgument("serial_port", default_value="/dev/ttyUSB0"),
        DeclareLaunchArgument("baud_rate", default_value="115200"),
        DeclareLaunchArgument("left_servo_id", default_value="1"),
        DeclareLaunchArgument("right_servo_id", default_value="2"),
        DeclareLaunchArgument("update_rate_hz", default_value="20.0"),
        DeclareLaunchArgument("state_request_timeout_ms", default_value="300"),
        DeclareLaunchArgument(
            "group_velocity_topic",
            default_value="servos/velocities",
            description="Float64MultiArray velocity command in joint inventory order.",
        ),
        GroupAction(condition=UnlessCondition(hardware), actions=[
            Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui",
                 condition=IfCondition(use_gui)),
            Node(package="joint_state_publisher", executable="joint_state_publisher",
                 condition=UnlessCondition(use_gui)),
        ]),
        Node(
            package="sms_sts_demo", executable="sms_sts_one_joint_node",
            name="sms_sts_multi_joint_node", output="screen", condition=IfCondition(hardware),
            parameters=[{
                "serial_port": LaunchConfiguration("serial_port"),
                "baud_rate": LaunchConfiguration("baud_rate"),
                "update_rate_hz": ParameterValue(LaunchConfiguration("update_rate_hz"), value_type=float),
                "state_request_timeout_ms": LaunchConfiguration("state_request_timeout_ms"),
                "group_velocity_topic": LaunchConfiguration("group_velocity_topic"),
                "servo_ids": ParameterValue(["[", LaunchConfiguration("left_servo_id"), ", ",
                              LaunchConfiguration("right_servo_id"), "]"], value_type=list[int]),
                "joint_names": ["left_wheel_joint", "right_wheel_joint"],
                "topic_prefixes": ["left_servo", "right_servo"],
            }],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_config],
            output="screen",
        ),
    ])
