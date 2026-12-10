from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    motor_config = PathJoinSubstitution(
        [FindPackageShare('hitech_bindings'), 'config', 'hitech_driver.yaml']
    )

    return LaunchDescription([

        Node(
            package='hitech_bindings',
            executable='hitech_driver',
            parameters=[
                motor_config
            ]
        ),
    ])
