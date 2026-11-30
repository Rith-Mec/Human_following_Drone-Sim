from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(                              # start the monitor node
            package='drone_control',       # which package it lives in
            executable='state_monitor',    # name registered in setup.py
            output='screen',               # print its logs in the terminal
        ),
        Node(                              # start the square flight node
            package='drone_control',
            executable='offboard_square',
            output='screen',
            parameters=[{                  # override parameter defaults
                'altitude': 3.0,
                'side': 5.0,
                'tolerance': 0.3,
                'hold_time': 2.0,
            }],
        ),
    ])