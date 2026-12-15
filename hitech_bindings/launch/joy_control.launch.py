from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([

        Node(
            package='joy',
            executable='game_controller_node',
            name='joy_inputs'
        ),

        Node(
            package='hitech_bindings',
            executable='joyControl.py',
            name='joy_bindings'
        )
    ])
