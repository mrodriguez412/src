"""Objectives 2a + 2b together: the CNN steers the arm sideways along the
shore, the height keeper adds the vertical command from the kinect depth.

ros2 launch tool_height_control arm_auto.launch.py model:=<2a checkpoint.pt> [clearance:=0.30] [reach_bias:=0.2]

   kinect image -> shore_follower_arm drive -> /arm_height/input (linear.x)
   kinect depth -> height_keeper (+ linear.z) -> /arm_mux/autoCommand -> arm IK

Deploy the tool, enter arm velocity mode, then hand the arm to them:
  ros2 service call /arm_mux/select topic_tools_interfaces/srv/MuxSelect "{topic: /arm_mux/autoCommand}"
"""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    arm = get_package_share_directory('shore_follower_arm')
    height = get_package_share_directory('tool_height_control')
    return LaunchDescription([
        DeclareLaunchArgument('model', description='Objective 2a checkpoint (.pt)'),
        DeclareLaunchArgument('clearance', default_value='0.30'),
        DeclareLaunchArgument('reach_bias', default_value='0.2'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(arm + '/launch/drive.launch.py'),
            launch_arguments={'model': LaunchConfiguration('model'),
                              'reach_bias': LaunchConfiguration('reach_bias'),
                              'output': '/arm_height/input'}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(height + '/launch/height_keeper.launch.py'),
            launch_arguments={'input': '/arm_height/input',
                              'output': '/arm_mux/autoCommand',
                              'clearance': LaunchConfiguration('clearance')}.items()),
    ])
