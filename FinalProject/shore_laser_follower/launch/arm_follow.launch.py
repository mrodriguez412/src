"""Arm follows the slab/earth interface detected by the line laser.

ros2 launch shore_laser_follower arm_follow.launch.py \
    [teleop:=true] [point_clouds:=true] [arm_joy_button:=6] [arm_auto_button:=7]

Start the simulation (Play) BEFORE this launch.
Then on the joystick: deploy (green) -> move (blue) -> arm_auto_button.
The truck stays on the joystick.
"""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    teleop = LaunchConfiguration('teleop')
    point_clouds = LaunchConfiguration('point_clouds')

    return LaunchDescription([
        DeclareLaunchArgument('teleop', default_value='true'),
        DeclareLaunchArgument('point_clouds', default_value='true'),
        DeclareLaunchArgument('arm_joy_button', default_value='6'),
        DeclareLaunchArgument('arm_auto_button', default_value='7'),

        # Depth images -> /vrep/line/points (and kinect cloud)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([get_package_share_directory('vrep_vsv_driver'),
                                           '/vsv_pc_min.launch.py']),
            condition=IfCondition(point_clouds)),

        # Robot stack + joystick + muxes
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([get_package_share_directory('vsv_teleop'),
                                           '/launch/vsv_teleop.launch.py']),
            launch_arguments={
                'arm_joy_button': LaunchConfiguration('arm_joy_button'),
                'arm_auto_button': LaunchConfiguration('arm_auto_button'),
            }.items(),
            condition=IfCondition(teleop)),

        Node(
            package='shore_laser_follower', executable='interface_detector',
            name='interface_detector', output='screen',
            parameters=[{
                'world_frame': 'world',
                'base_frame': 'VSV/base',
                'lateral_axis': 1,          # VSV/base: x forward, y left (checked)
                'lateral_sign': -1.0,       # arm on the right: s = -y
                's_start': 0.0,
                'use_geometry': True,
                'use_color': True,          # earth is as flat as the slabs in the sim
                'flip_color': True,         # depth is flipped by image_flip, color is not
                'exg_threshold': 35.0,
                'saturation_threshold': 0.5,
                'max_rejects': 20,
                'ransac_threshold': 0.02,
                'ransac_iterations': 100,
                'min_run': 5,
                'max_jump': 0.5,
                'max_points': 500,
                'tool_frame': 'VSV/Tool',
                'self_filter_radius': 0.6,
                'grid_resolution': 0.1,
                'map_rate': 2.0,
            }],
            remappings=[('~/points', '/vrep/line/points'),
                        ('~/image', '/vrep/line/image')]),

        Node(
            package='shore_laser_follower', executable='arm_controller',
            name='arm_controller', output='screen',
            parameters=[{
                'world_frame': 'world',
                'base_frame': 'VSV/base',
                'tool_frame': 'VSV/Tool',
                'longitudinal_axis': 0,     # VSV/base x forward (checked)
                'lateral_axis': 1,          # VSV/base y left (checked)
                'lateral_to_twist_x': True,  # arm_ik: x = lateral, away from the truck
                'lateral_twist_sign': -1.0,  # away from the truck = -y of VSV/base
                'k_lateral': 1.0,
                'k_vertical': 1.0,
                'max_velocity': 0.3,
                'max_down_velocity': 0.1,
                'clearance': 0.3,
                'fit_window': 1.5,
                'fit_degree': 1,
                'grid_resolution': 0.1,     # same as interface_detector
                'obstacle_radius': 0.5,
                # teleop_geom already publishes -pi/2 in move mode; publishing
                # here too would fight the park button.
                'publish_tool_orientation': False,
            }],
            remappings=[
                ('~/interface_path', '/interface_detector/interface_path'),
                ('~/height_map', '/interface_detector/height_map'),
                ('~/twist', '/arm_mux/autoCommand'),
                ('~/tool_orientation', '/arm_ik/tool_orientation'),
            ]),
    ])
