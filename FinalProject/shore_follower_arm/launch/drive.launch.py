"""Let the CNN steer the arm laterally.

ros2 launch shore_follower_arm drive.launch.py model:=<checkpoint.pt> [regression:=false]

The node publishes on /arm_mux/autoCommand. Deploy the tool (green), enter
velocity mode (blue), then switch the arm mux to the network:
  ros2 service call /arm_mux/select topic_tools_interfaces/srv/MuxSelect "{topic: /arm_mux/autoCommand}"
and back to the joystick with topic /teleop_arm/twistCommand.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('model', description='trained checkpoint (.pt)'),
        DeclareLaunchArgument('regression', default_value='false'),
        DeclareLaunchArgument('lateral_speed', default_value='0.4',
                              description='arm lateral speed [m/s] when the network is sure'),
        Node(package='shore_follower_arm', executable='drive', name='shore_follower_arm_drive',
             parameters=[{
                 'model': LaunchConfiguration('model'),
                 'regression': ParameterValue(LaunchConfiguration('regression'), value_type=bool),
                 'lateral_speed': ParameterValue(LaunchConfiguration('lateral_speed'),
                                                 value_type=float),
                 'dropout': 0.5,
             }],
             remappings=[('~/image', '/vrep/kision/image'),
                         ('~/twist', '/arm_mux/autoCommand')],
             output='screen'),
    ])
