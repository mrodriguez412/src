"""Objective 2b: vertical arm control from the kinect depth image.

ros2 launch tool_height_control height_keeper.launch.py \
    [input:=/arm_height/input] [output:=/arm_mux/autoCommand] [clearance:=0.10]

The node adds linear.z to the lateral command it receives on `input` and
publishes the merged twist on `output` (the arm mux's autonomous input).
  - with Objective 2a: start shore_follower_arm drive.launch.py with
    output:=/arm_height/input (both together: arm_auto.launch.py);
  - joystick lateral + automatic height: input:=/teleop_arm/twistCommand.
Then switch the arm mux to /arm_mux/autoCommand.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('input', default_value='/arm_height/input',
                              description='lateral arm command to pass through'),
        DeclareLaunchArgument('output', default_value='/arm_mux/autoCommand'),
        DeclareLaunchArgument('clearance', default_value='0.10',
                              description='target gap [m] between the tool bottom and the highest surface'),
        Node(package='tool_height_control', executable='height_keeper', name='height_keeper',
             parameters=[{
                 'clearance': ParameterValue(LaunchConfiguration('clearance'), value_type=float),
                 'tool_bottom_offset': 0.20,
                 'tool_radius': 0.55,
                 'lookahead_time': 0.6,
                 'max_up_speed': 0.6,
                 'max_down_speed': 0.3,
             }],
             remappings=[('~/depth', '/vrep/kision/depth'),
                         ('~/camera_info', '/vrep/kision/camera_info'),
                         ('~/input', LaunchConfiguration('input')),
                         ('~/output', LaunchConfiguration('output'))],
             output='screen'),
    ])
