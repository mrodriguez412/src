"""Let the CNN steer the arm laterally.

ros2 launch shore_follower_arm drive.launch.py model:=<checkpoint.pt> [regression:=false]
    [output:=/arm_mux/autoCommand]

With the height keeper (Objective 2b) use tool_height_control arm_auto.launch.py,
which starts this node with output:=/arm_height/input.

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
        DeclareLaunchArgument('output', default_value='/arm_mux/autoCommand',
                              description='where the lateral arm command goes'),
        DeclareLaunchArgument('reach_bias', default_value='0.2',
                              description='constant outward arm speed [m/s] added to the network output'),
        DeclareLaunchArgument('lateral_speed', default_value='0.7',
                              description='arm lateral speed [m/s] when the network is sure'),
        Node(package='shore_follower_arm', executable='drive', name='shore_follower_arm_drive',
             parameters=[{
                 'model': LaunchConfiguration('model'),
                 'regression': ParameterValue(LaunchConfiguration('regression'), value_type=bool),
                 'reach_bias': ParameterValue(LaunchConfiguration('reach_bias'), value_type=float),
                 'lateral_speed': ParameterValue(LaunchConfiguration('lateral_speed'),
                                                 value_type=float),
                 'dropout': 0.5,
             }],
             remappings=[('~/image', '/vrep/kision/image'),
                         ('~/twist', LaunchConfiguration('output'))],
             output='screen'),
    ])
