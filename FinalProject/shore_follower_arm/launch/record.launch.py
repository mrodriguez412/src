"""Record kinect images labelled with the operator's arm lateral command.

ros2 launch shore_follower_arm record.launch.py out_dir:=<folder> [toggle_button:=3]

Images go to <out_dir>/NNNN/NNNN.png and labels to <out_dir>/labels.txt
(appended, never wiped). Use one folder for train and another for val.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('out_dir', description='dataset folder (train or val)'),
        DeclareLaunchArgument('toggle_button', default_value='3',
                              description='joystick button index that pauses/resumes recording'),
        DeclareLaunchArgument('label_threshold', default_value='0.15',
                              description='|linear.x| (arm reach speed) [m/s] above which the label is a move'),
        Node(package='shore_follower_arm', executable='record', name='shore_follower_arm_record',
             parameters=[{
                 'out_dir': LaunchConfiguration('out_dir'),
                 'toggle_button': ParameterValue(LaunchConfiguration('toggle_button'), value_type=int),
                 'label_threshold': ParameterValue(LaunchConfiguration('label_threshold'),
                                                   value_type=float),
                 'min_displacement': 0.15,  # ~1/10 of the kinect footprint: no near-duplicates
                 'max_image_per_type': 1500,
             }],
             remappings=[('~/image', '/vrep/kision/image'),
                         ('~/twist', '/teleop_arm/twistCommand'),
                         ('~/joy', '/joy')],
             output='screen'),
    ])
