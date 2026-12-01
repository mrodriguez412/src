#!/usr/bin/env python3
"""Detect the slab/earth interface on each line laser scan.

Subscribes:  ~/points (sensor_msgs/PointCloud2), default /vrep/line/points
             ~/image  (sensor_msgs/Image rgb8, 1 x N), default /vrep/line/image
             TF  base_frame <- cloud frame, world_frame <- cloud frame
Publishes:   ~/interface_point (geometry_msgs/PointStamped) last detection, world frame
             ~/interface_path  (nav_msgs/Path)              last max_points detections, world frame
             ~/markers         (visualization_msgs/MarkerArray) debug: profile inliers/outliers
             ~/height_map      (sensor_msgs/PointCloud2) 2.5D grid (cell center, max z), world frame

A point is "slab" when it is flat (RANSAC inlier on the height profile) AND
slab-colored. In the sim the earth is as flat as the slabs, so the color does
most of the work; the geometry still rejects obstacles lying on the slabs.
The profile starts at the truck (s = s_start) and goes towards the arm side.

The interface path is meant to be reused by the truck controller (objective 3).
"""
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from geometry_msgs.msg import Point, PointStamped, PoseStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import Image, PointCloud2, PointField
from std_msgs.msg import Header
from sensor_msgs_py import point_cloud2
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from shore_laser_follower.geometry import (
    HeightGrid, apply_transform, find_interface_index, fit_line_ransac, slab_color_mask,
    transform_to_matrix)


class InterfaceDetector(Node):
    def __init__(self):
        super().__init__('interface_detector')
        p = self.declare_parameter
        self.world_frame = p('world_frame', 'world').value
        self.base_frame = p('base_frame', 'VSV/base').value
        # VSV/base: x forward, y left, z up. The arm is on the right (-y),
        # so s = -y goes from the truck towards the arm side.
        self.lateral_axis = p('lateral_axis', 1).value      # 0=x, 1=y, 2=z of base_frame
        self.lateral_sign = p('lateral_sign', -1.0).value
        self.s_start = p('s_start', 0.0).value              # ignore the profile before this [m]
        self.use_geometry = p('use_geometry', True).value
        self.use_color = p('use_color', True).value
        self.flip_color = p('flip_color', True).value       # depth goes through image_flip, not color
        self.exg_threshold = p('exg_threshold', 35.0).value
        self.sat_threshold = p('saturation_threshold', 0.5).value
        self.max_rejects = p('max_rejects', 20).value       # then the gate is reset
        self.ransac_threshold = p('ransac_threshold', 0.02).value
        self.ransac_iterations = p('ransac_iterations', 100).value
        self.min_run = p('min_run', 5).value
        self.max_jump = p('max_jump', 0.5).value            # gating between 2 detections [m]
        self.max_points = p('max_points', 500).value
        # 2.5D height map
        self.tool_frame = p('tool_frame', 'VSV/Tool').value
        self.self_filter_radius = p('self_filter_radius', 0.6).value  # ignore laser hits on the tool
        self.grid = HeightGrid(p('grid_resolution', 0.1).value)
        map_rate = p('map_rate', 2.0).value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.path = deque(maxlen=self.max_points)
        self.last_world = None
        self.rejects = 0
        self.rgb = None

        self.point_pub = self.create_publisher(PointStamped, '~/interface_point', 1)
        self.path_pub = self.create_publisher(Path, '~/interface_path', 1)
        self.marker_pub = self.create_publisher(MarkerArray, '~/markers', 1)
        self.map_pub = self.create_publisher(PointCloud2, '~/height_map', 1)
        self.sub = self.create_subscription(PointCloud2, '~/points', self.cloud_cb, 1)
        self.img_sub = self.create_subscription(Image, '~/image', self.image_cb, 1)
        self.create_timer(1.0 / map_rate, self.publish_height_map)
        self.get_logger().info('Interface detector ready')

    def lookup(self, target, source, stamp):
        try:
            t = self.tf_buffer.lookup_transform(target, source, stamp, Duration(seconds=0.1))
            return transform_to_matrix(t.transform)
        except TransformException as ex:
            self.get_logger().warn(f'TF {source} -> {target}: {ex}', throttle_duration_sec=2.0)
            return None

    def image_cb(self, msg):
        if msg.encoding not in ('rgb8', 'bgr8'):
            self.get_logger().warn(f'Unsupported line image encoding {msg.encoding}',
                                   throttle_duration_sec=5.0)
            return
        rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        rgb = rgb[:, :msg.width * 3].reshape(-1, 3)
        if msg.encoding == 'bgr8':
            rgb = rgb[:, ::-1]
        self.rgb = rgb[::-1] if self.flip_color else rgb

    def cloud_cb(self, msg):
        # Keep NaNs to stay aligned with the color image, filter afterwards
        pts = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=False)
        valid = np.isfinite(pts).all(axis=1)
        if valid.sum() < 10:
            return
        stamp = Time.from_msg(msg.header.stamp)
        to_base = self.lookup(self.base_frame, msg.header.frame_id, stamp)
        to_world = self.lookup(self.world_frame, msg.header.frame_id, stamp)
        if to_base is None or to_world is None:
            return

        self.update_height_map(pts[valid], to_world, stamp)

        slab = np.ones(len(pts), dtype=bool)
        if self.use_color:
            if self.rgb is None or len(self.rgb) != len(pts):
                self.get_logger().warn('No line image matching the cloud yet',
                                       throttle_duration_sec=5.0)
                return
            slab &= slab_color_mask(self.rgb, self.exg_threshold, self.sat_threshold)
        pts, slab = pts[valid], slab[valid]

        # 1D profile in the truck frame: s from the truck towards the arm side, z height
        base_pts = apply_transform(to_base, pts)
        s = self.lateral_sign * base_pts[:, self.lateral_axis]
        keep = s >= self.s_start
        if keep.sum() < 10:
            return
        order = np.argsort(s[keep])
        s, z = s[keep][order], base_pts[keep][order, 2]
        cloud_pts, slab = pts[keep][order], slab[keep][order]

        if self.use_geometry:
            inliers, _line = fit_line_ransac(s, z, self.ransac_threshold, self.ransac_iterations)
            if inliers is None:
                return
            slab &= inliers
        self.publish_markers(msg.header, cloud_pts, slab)

        idx = find_interface_index(slab, self.min_run)
        if idx is None:
            return
        p_world = apply_transform(to_world, cloud_pts[idx])[0]

        # Gating: reject jumps, but reset after max_rejects in a row
        # (the interface may come back far away after leaving the view)
        if self.last_world is not None and self.rejects < self.max_rejects and \
                np.linalg.norm(p_world[:2] - self.last_world[:2]) > self.max_jump:
            self.rejects += 1
            return
        self.rejects = 0
        self.last_world = p_world
        self.path.append(p_world)
        self.publish_interface(msg.header.stamp, p_world)

    def update_height_map(self, pts, to_world, stamp):
        world_pts = apply_transform(to_world, pts)
        tool = self.lookup(self.world_frame, self.tool_frame, stamp)
        if tool is not None:
            far = np.linalg.norm(world_pts - tool[:3, 3], axis=1) > self.self_filter_radius
            world_pts = world_pts[far]
        self.grid.insert(world_pts)

    def publish_height_map(self):
        arr = self.grid.as_array().astype(np.float32)
        if len(arr) == 0:
            return
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = self.world_frame
        fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, n in enumerate('xyz')]
        self.map_pub.publish(point_cloud2.create_cloud(header, fields, arr))

    def publish_interface(self, stamp, p_world):
        ps = PointStamped()
        ps.header.stamp = stamp
        ps.header.frame_id = self.world_frame
        ps.point = Point(x=float(p_world[0]), y=float(p_world[1]), z=float(p_world[2]))
        self.point_pub.publish(ps)

        path = Path()
        path.header = ps.header
        for p in self.path:
            pose = PoseStamped()
            pose.header = ps.header
            pose.pose.position = Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.path_pub.publish(path)

    def publish_markers(self, header, cloud_pts, inliers):
        """Green = slab, red = earth/relief, in the cloud frame."""
        markers = MarkerArray()
        for i, (mask, color) in enumerate(((inliers, (0.0, 1.0, 0.0)),
                                           (~inliers, (1.0, 0.0, 0.0)))):
            m = Marker()
            m.header = header
            m.ns = 'profile'
            m.id = i
            m.type = Marker.POINTS
            m.action = Marker.ADD
            m.scale.x = m.scale.y = 0.03
            m.color.r, m.color.g, m.color.b = color
            m.color.a = 1.0
            m.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))
                        for p in cloud_pts[mask]]
            markers.markers.append(m)
        self.marker_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = InterfaceDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
