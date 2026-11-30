from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    serial_port = LaunchConfiguration("serial_port")
    baud_rate = LaunchConfiguration("baud_rate")
    counts_per_revolution = LaunchConfiguration("counts_per_revolution")

    xacro_file = PathJoinSubstitution([
        FindPackageShare("tt_motor_control"), "urdf", "robot.urdf.xacro"
    ])
    controllers_file = PathJoinSubstitution([
        FindPackageShare("tt_motor_control"), "config", "controllers.yaml"
    ])

    robot_description = {
        "robot_description": Command([
            "xacro ", xacro_file,
            " serial_port:=", serial_port,
            " baud_rate:=", baud_rate,
            " counts_per_revolution:=", counts_per_revolution,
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
        DeclareLaunchArgument("serial_port", default_value="/dev/ttyACM0"),
        DeclareLaunchArgument("baud_rate", default_value="115200"),
        DeclareLaunchArgument("counts_per_revolution", default_value="576"),
        robot_state_publisher,
        control_node,
        joint_state_spawner,
        trajectory_spawner,
    ])
