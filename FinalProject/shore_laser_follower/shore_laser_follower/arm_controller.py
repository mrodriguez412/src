#!/usr/bin/env python3
"""Keep the arm tool above the slab/earth interface.

Subscribes:  ~/interface_path (nav_msgs/Path, world frame) from interface_detector
             ~/height_map     (sensor_msgs/PointCloud2, world frame) from interface_detector
             TF  base_frame <- world_frame, base_frame <- tool_frame
Publishes:   ~/twist            (geometry_msgs/Twist) -> /arm_mux/autoCommand
             ~/tool_orientation (std_msgs/Float32)    -> /arm_ik/tool_orientation
             ~/target           (geometry_msgs/PointStamped) debug, base frame

Control law (all vectors in base_frame, i.e. attached to the truck):
    v = sat(v_ff + K * (p_target - p_tool))
    v_ff = d p_target / dt   (compensates the truck motion)

How vsv_arm_ik uses the twist (see vrep_vsv_driver/vsv_arm_ik.py):
  - it integrates an internal OPEN-LOOP setpoint at 10 Hz, clamped to max_velocity;
  - its IK frame is x = lateral (towards the earth), y = forward, z = up
    (arm_ik.py comment), i.e. NOT the convention of the project statement
    -> lateral_to_twist_x below. TODO: confirm with a manual test.
  - no twist for 0.5 s -> the arm stops: we always publish, zero if no target.
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Point, PointStamped, Twist
from nav_msgs.msg import Path
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float32
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from shore_laser_follower.geometry import (
    HeightGrid, apply_transform, fit_local_curve, interface_target, transform_to_matrix)


def sat(v, lo, hi):
    return min(max(v, lo), hi)


class ArmController(Node):
    def __init__(self):
        super().__init__('arm_controller')
        p = self.declare_parameter
        self.world_frame = p('world_frame', 'world').value
        self.base_frame = p('base_frame', 'VSV/base').value
        self.tool_frame = p('tool_frame', 'VSV/Tool').value
        # VSV/base: x forward, y left, z up (checked in the sim).
        self.long_axis = p('longitudinal_axis', 0).value
        self.lat_axis = p('lateral_axis', 1).value
        # arm_ik x = lateral, away from the truck = -y of VSV/base.
        self.lateral_to_twist_x = p('lateral_to_twist_x', True).value
        self.lateral_sign = p('lateral_twist_sign', -1.0).value

        self.rate = p('rate', 10.0).value
        self.k_lat = p('k_lateral', 1.0).value          # [1/s]
        self.k_z = p('k_vertical', 1.0).value           # [1/s]
        self.v_max = p('max_velocity', 0.3).value       # [m/s]
        self.v_down_max = p('max_down_velocity', 0.1).value  # slower towards the ground
        self.use_feedforward = p('use_feedforward', True).value
        self.lateral_offset = p('lateral_offset', 0.0).value  # target offset from the interface
        self.clearance = p('clearance', 0.3).value      # tool height above the ground [m]
        self.window = p('fit_window', 1.5).value        # +/- [m] around the tool for the fit
        self.fit_degree = p('fit_degree', 1).value
        self.min_fit_points = p('min_fit_points', 5).value
        self.grid_resolution = p('grid_resolution', 0.1).value  # same as interface_detector
        self.obstacle_radius = p('obstacle_radius', 0.5).value  # tool footprint + margin [m]
        self.tool_angle = p('tool_orientation', -math.pi / 2).value
        self.publish_tool = p('publish_tool_orientation', True).value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.path_world = None
        self.grid = None
        self.last_target = None

        self.twist_pub = self.create_publisher(Twist, '~/twist', 1)
        self.tool_pub = self.create_publisher(Float32, '~/tool_orientation', 1)
        self.target_pub = self.create_publisher(PointStamped, '~/target', 1)
        self.create_subscription(Path, '~/interface_path', self.path_cb, 1)
        self.create_subscription(PointCloud2, '~/height_map', self.map_cb, 1)
        self.timer = self.create_timer(1.0 / self.rate, self.timer_cb)
        self.get_logger().info('Arm controller ready')

    def path_cb(self, msg):
        if msg.poses:
            self.path_world = np.array([[q.pose.position.x, q.pose.position.y, q.pose.position.z]
                                        for q in msg.poses])

    def map_cb(self, msg):
        arr = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'))
        self.grid = HeightGrid.from_array(arr, self.grid_resolution)

    def lookup(self, target, source):
        try:
            t = self.tf_buffer.lookup_transform(target, source, Time())
            return transform_to_matrix(t.transform)
        except TransformException as ex:
            self.get_logger().warn(f'TF {source} -> {target}: {ex}', throttle_duration_sec=2.0)
            return None

    def compute_target(self, tool):
        """Target tool position in base_frame, or None. tool: (3,) in base_frame."""
        if self.path_world is None:
            return None
        world_to_base = self.lookup(self.base_frame, self.world_frame)
        base_to_world = self.lookup(self.world_frame, self.base_frame)
        if world_to_base is None or base_to_world is None:
            return None
        pts = apply_transform(world_to_base, self.path_world)

        # Interface points around the tool, along the truck
        near = np.abs(pts[:, self.long_axis] - tool[self.long_axis]) < self.window
        if near.sum() < self.min_fit_points:
            return None
        local = pts[near]
        coeffs = fit_local_curve(local[:, [self.long_axis, self.lat_axis]], self.fit_degree)
        lat = interface_target(coeffs, tool[self.long_axis])
        if lat is None:
            return None

        target = tool.copy()
        target[self.lat_axis] = lat + self.lateral_offset
        # Height: highest ground seen around the target (2.5D map, conservative);
        # fallback: the interface points lie on the ground.
        # Heights are computed in world, then the target goes back to base_frame.
        tw = apply_transform(base_to_world, target)[0]
        ground = np.median(self.path_world[near, 2])
        if self.grid is not None:
            h = self.grid.max_height(tw[0], tw[1], self.obstacle_radius)
            if h is not None:
                ground = max(h, ground)
        tw[2] = ground + self.clearance
        return apply_transform(world_to_base, tw)[0]

    def timer_cb(self):
        twist = Twist()
        base_from_tool = self.lookup(self.base_frame, self.tool_frame)
        target = None
        if base_from_tool is not None:
            tool = base_from_tool[:3, 3]
            target = self.compute_target(tool)

        if target is not None:
            v_ff = np.zeros(3)
            if self.use_feedforward and self.last_target is not None:
                v_ff = (target - self.last_target) * self.rate
            err = target - tool
            v_lat = sat(v_ff[self.lat_axis] + self.k_lat * err[self.lat_axis],
                        -self.v_max, self.v_max)
            v_z = sat(v_ff[2] + self.k_z * err[2], -self.v_down_max, self.v_max)

            v_lat *= self.lateral_sign
            if self.lateral_to_twist_x:
                twist.linear.x = v_lat
            else:
                twist.linear.y = v_lat
            twist.linear.z = v_z
            self.publish_target(target)
        self.last_target = target

        # Always publish: a zero twist keeps arm_ik in velocity mode and holds the arm
        self.twist_pub.publish(twist)
        if self.publish_tool:
            self.tool_pub.publish(Float32(data=float(self.tool_angle)))

    def publish_target(self, target):
        ps = PointStamped()
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.header.frame_id = self.base_frame
        ps.point = Point(x=float(target[0]), y=float(target[1]), z=float(target[2]))
        self.target_pub.publish(ps)


def main(args=None):
    rclpy.init(args=args)
    node = ArmController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
