from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        # Safe default: the node watches and logs but sends only zero commands.
        # Start it with   enable_motion:=true   when you want the drone to move.
        DeclareLaunchArgument('enable_motion', default_value='false'),
        DeclareLaunchArgument('image_topic', default_value='/drone/image_raw'),

        Node(
            package='drone_control',
            executable='follower',
            name='follower',
            output='screen',
            parameters=[{
                'image_topic': ParameterValue(
                    LaunchConfiguration('image_topic'), value_type=str),
                'enable_motion': ParameterValue(
                    LaunchConfiguration('enable_motion'), value_type=bool),
                'model': 'yolo11n.pt',
                'imgsz': 640,
                'conf': 0.15,            # low threshold: simulated people are "unusual"
                'show': True,
                'desired_height': 0.35,  # tune after watching the preview (see guide)
                'k_yaw': 1.5,
                'k_fwd': 4.0,
                'max_fwd': 3.0,
                'max_yaw': 1.0,
                'deadband': 0.05,          # ignore small errors in height
                'k_z': 0.8,
                'min_alt':1.0,
            }],
        ),
    ])