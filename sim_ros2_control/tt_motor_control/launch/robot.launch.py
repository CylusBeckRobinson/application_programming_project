from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    natural_frequency = LaunchConfiguration("natural_frequency")
    damping_ratio = LaunchConfiguration("damping_ratio")
    sim_max_velocity = LaunchConfiguration("sim_max_velocity")
    sim_max_acceleration = LaunchConfiguration("sim_max_acceleration")

    xacro_file = PathJoinSubstitution([
        FindPackageShare("tt_motor_control"), "urdf", "robot.urdf.xacro"
    ])
    controllers_file = PathJoinSubstitution([
        FindPackageShare("tt_motor_control"), "config", "controllers.yaml"
    ])

    robot_description = {
        "robot_description": Command([
            "xacro ", xacro_file,
            " natural_frequency:=", natural_frequency,
            " damping_ratio:=", damping_ratio,
            " sim_max_velocity:=", sim_max_velocity,
            " sim_max_acceleration:=", sim_max_acceleration,
        ])
    }

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, controllers_file],
        output="both",
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[robot_description],
        output="both",
    )

    joint_state_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    trajectory_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_trajectory_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("natural_frequency", default_value="5.0"),
        DeclareLaunchArgument("damping_ratio", default_value="0.8"),
        DeclareLaunchArgument("sim_max_velocity", default_value="1.5"),
        DeclareLaunchArgument("sim_max_acceleration", default_value="8.0"),
        robot_state_publisher,
        control_node,
        joint_state_spawner,
        trajectory_spawner,
    ])
