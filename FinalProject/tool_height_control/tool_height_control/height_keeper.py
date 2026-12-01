#!/usr/bin/env python3
"""Objective 2b: keep the tool as low as possible without hitting the ground.

The kinect on the tool looks straight down at the ground ~0.43 m ahead of the
tool, so it never sees what is directly under the tool. It does see that spot
a moment earlier. The node therefore:

1. projects a grid of depth pixels into 3D world points (camera model + TF):
   the surface heights where the kinect is looking;
2. keeps the points of the last few seconds (a short-term elevation memory);
3. takes the highest remembered surface under the tool's footprint, now and
   at the position the tool will reach in `lookahead_time`;
4. the tool is a 1 m bar lying across the driving direction, wider than what
   the kinect sees. So it also fits a plane to the remembered points near the
   tool (the local slope) and evaluates it at the four corners of the tool's
   bottom face. On a slope, the uphill end of the bar sets the height;
5. commands the vertical arm speed towards
       required tool z = highest surface + tool_bottom_offset + clearance
   climbing fast and descending slowly.

The vertical command is merged with whatever lateral command arrives on
~/input (Objective 2a's network, or the joystick) and the result is published
on ~/output for the arm mux. With no input, the lateral speed is zero.

Measured in treasure_search.ttt:
  - kinect depth (32FC1) = metres along the optical axis, rows bottom-up
    (the vsv_pc launch flips it), far clip 3.5 m;
  - the tool is a 0.2 x 0.4 x 1.0 m box; its bottom is 0.20 m below the
    tool origin, and its long axis is horizontal (half length 0.5 m);
  - on flat ground the arm cannot bring the tool bottom lower than ~7 cm.
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import Twist
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32MultiArray
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener


def quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def depth_to_array(msg):
    dtype = '>f4' if msg.is_bigendian else '<f4'
    a = np.frombuffer(bytes(msg.data), dtype=dtype)
    return a.reshape(msg.height, msg.step // 4)[:, :msg.width]


def distance_to_segment(px, py, ax, ay, bx, by):
    """Horizontal distance from points (px, py) to the segment a-b."""
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    if L2 < 1e-9:
        return np.hypot(px - ax, py - ay)
    t = np.clip(((px - ax) * dx + (py - ay) * dy) / L2, 0.0, 1.0)
    return np.hypot(px - (ax + t * dx), py - (ay + t * dy))


class HeightKeeper(Node):
    def __init__(self):
        super().__init__('height_keeper')
        p = self.declare_parameter
        self.world_frame = p('world_frame', 'world').value
        self.tool_frame = p('tool_frame', 'VSV/Tool').value
        self.flip_vertical = p('flip_vertical', True).value
        self.stride = p('pixel_stride', 8).value
        self.far_clip = p('far_clip', 3.5).value
        self.memory_time = p('memory_time', 8.0).value
        self.tool_bottom = p('tool_bottom_offset', 0.20).value
        self.tool_radius = p('tool_radius', 0.55).value
        # tool bottom face in the tool frame: x +-half_width, z +-half_length (y is up)
        self.tool_half_width = p('tool_half_width', 0.10).value
        self.tool_half_length = p('tool_half_length', 0.50).value
        self.fit_radius = p('slope_fit_radius', 0.6).value
        self.max_extrapolation = p('max_slope_extrapolation', 0.4).value
        # The kinect sees a ~0.3 m strip ahead of the tool centre, the bar is
        # 1 m long across it: its ends are usually over ground never observed.
        # There, assume the ground may rise by unseen_slope x (distance to the
        # nearest observed point). 0 = trust the plane fit only.
        self.unseen_slope = p('unseen_slope', 0.3).value
        self.seen_tolerance = p('seen_tolerance', 0.08).value
        self.lookahead = p('lookahead_time', 0.6).value
        self.clearance = p('clearance', 0.30).value
        self.gain = p('gain', 4.0).value
        self.max_up = p('max_up_speed', 1.0).value
        self.max_down = p('max_down_speed', 0.5).value
        self.input_timeout = p('input_timeout', 0.5).value
        self.data_timeout = p('data_timeout', 0.5).value
        self.enabled = p('enabled', True).value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.K = None
        self.pts = np.zeros((0, 3), np.float32)   # remembered world points
        self.pts_t = np.zeros(0)                   # their timestamps
        self.last_depth_time = -1e9
        self.view_top = None                       # highest surface in the current view
        self.input = Twist()
        self.input_time = -1e9
        self.prev_tool = None                      # (t, x, y) for the velocity estimate
        self.vel = np.zeros(2)
        self.prev_target = None                    # (t, target) for the feed-forward
        self.target_rate = 0.0

        self.create_subscription(CameraInfo, '~/camera_info', self.info_cb, 1)
        self.create_subscription(Image, '~/depth', self.depth_cb, qos_profile_sensor_data)
        self.create_subscription(Twist, '~/input', self.input_cb, 1)
        self.pub = self.create_publisher(Twist, '~/output', 1)
        self.state_pub = self.create_publisher(Float32MultiArray, '~/state', 1)
        self.create_timer(0.05, self.control_cb)
        self.get_logger().info(
            'Height keeper: clearance %.2f m under the tool, up %.2f / down %.2f m/s, '
            'lookahead %.1f s' % (self.clearance, self.max_up, self.max_down, self.lookahead))

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def info_cb(self, msg):
        self.K = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])  # fx, fy, cx, cy

    def input_cb(self, msg):
        self.input = msg
        self.input_time = self.now()

    def depth_cb(self, msg):
        if self.K is None:
            return
        try:
            t = self.tf_buffer.lookup_transform(self.world_frame, msg.header.frame_id, Time())
        except TransformException as e:
            self.get_logger().warn('No camera pose: %s' % e, throttle_duration_sec=5.0)
            return
        d = depth_to_array(msg)
        if self.flip_vertical:
            d = d[::-1]
        fx, fy, cx, cy = self.K
        s = self.stride
        v, u = np.mgrid[s // 2:d.shape[0]:s, s // 2:d.shape[1]:s]
        z = d[v, u]
        ok = (z > 0.01) & (z < self.far_clip - 0.01)
        if not ok.any():
            self.view_top = None
            return
        u, v, z = u[ok], v[ok], z[ok]
        cam = np.stack([(u - cx) / fx * z, (v - cy) / fy * z, z])   # optical frame
        R = quat_to_matrix(t.transform.rotation)
        tr = t.transform.translation
        world = (R @ cam).T + np.array([tr.x, tr.y, tr.z])
        now = self.now()
        self.view_top = float(world[:, 2].max())
        self.last_depth_time = now
        keep = self.pts_t > now - self.memory_time
        self.pts = np.vstack([self.pts[keep], world.astype(np.float32)])
        self.pts_t = np.concatenate([self.pts_t[keep], np.full(len(world), now)])

    def tool_corners(self, tool_tf):
        """Bottom-face corners of the tool, as offsets from the tool origin in
        the world frame. The bar is not exactly level (it rolls a few degrees
        with the arm pose), so each corner has its own height."""
        corners = np.array([[sx * self.tool_half_width, -self.tool_bottom, sz * self.tool_half_length]
                            for sx in (-1, 1) for sz in (-1, 1)])
        return (quat_to_matrix(tool_tf.rotation) @ corners.T).T

    @staticmethod
    def fit_plane(pts):
        """Least-squares ground plane z = c0 + c1 dx + c2 dy around the points'
        mean, or None if the points do not spread in 2D (cross slope unknown)."""
        if len(pts) < 30:
            return None
        mean = pts[:, :2].mean(axis=0)
        xy = pts[:, :2] - mean
        if np.linalg.eigvalsh(np.cov(xy.T))[0] < 0.05 ** 2:
            return None
        A = np.column_stack([np.ones(len(pts)), xy])
        coef, *_ = np.linalg.lstsq(A, pts[:, 2], rcond=None)
        return mean, coef

    def control_cb(self):
        now = self.now()
        try:
            tt = self.tf_buffer.lookup_transform(self.world_frame, self.tool_frame, Time())
        except TransformException:
            return
        tool = tt.transform.translation
        # tool horizontal velocity, low-pass filtered
        if self.prev_tool is not None and now > self.prev_tool[0]:
            dt = now - self.prev_tool[0]
            v = np.array([tool.x - self.prev_tool[1], tool.y - self.prev_tool[2]]) / dt
            self.vel = 0.8 * self.vel + 0.2 * v
        self.prev_tool = (now, tool.x, tool.y)

        out = Twist()
        if now - self.input_time < self.input_timeout:
            out.linear.x = self.input.linear.x
            out.linear.y = self.input.linear.y

        nan = float('nan')
        target = surface = plane_top = nan
        vz = 0.0
        candidates = []
        if self.enabled and now - self.last_depth_time < self.data_timeout and len(self.pts):
            corners = self.tool_corners(tt.transform)
            drop = -corners[:, 2].min()          # lowest corner, below the tool origin
            ahead = self.vel * self.lookahead
            ax, ay = tool.x, tool.y
            dist = distance_to_segment(self.pts[:, 0], self.pts[:, 1], ax, ay, ax + ahead[0], ay + ahead[1])
            # 1. highest remembered surface under the tool, now and ahead
            near = dist < self.tool_radius
            if near.any():
                surface = float(self.pts[near, 2].max())
            # 2. whatever is in view right now (at most ~0.7 m ahead of the tool)
            if self.view_top is not None:
                surface = self.view_top if np.isnan(surface) else max(surface, self.view_top)
            if not np.isnan(surface):
                candidates.append(surface + drop)
            # 3. local slope: fitted plane under each corner of the bar, now and ahead
            plane = self.fit_plane(self.pts[dist < self.fit_radius])
            if plane is not None and not np.isnan(surface):
                mean, coef = plane
                cxy = np.vstack([corners[:, :2], corners[:, :2] + ahead]) + np.array([ax, ay]) - mean
                cz = np.concatenate([corners[:, 2], corners[:, 2]])
                ground = coef[0] + cxy @ coef[1:]
                # a plane is a local model: do not let it extrapolate wildly
                ground = np.minimum(ground, surface + self.max_extrapolation)
                plane_top = float(ground.max())
                candidates.append(float((ground - cz).max()))   # origin z putting every corner on the plane
            # 4. corners over ground never observed: bound how high it could be
            fit = self.pts[dist < self.fit_radius + self.tool_half_length]
            if self.unseen_slope > 0 and len(fit):
                cw = np.vstack([corners[:, :2], corners[:, :2] + ahead]) + np.array([ax, ay])
                cz = np.concatenate([corners[:, 2], corners[:, 2]])
                d2 = ((cw[:, None, :] - fit[None, :, :2]) ** 2).sum(axis=2)
                j = d2.argmin(axis=1)
                d = np.sqrt(d2[np.arange(len(cw)), j])
                bound = fit[j, 2] + self.unseen_slope * np.maximum(0.0, d - self.seen_tolerance)
                candidates.append(float((bound - cz).max()))
        if candidates:
            target = max(candidates) + self.clearance
            # feed-forward: when the required height is rising (climbing a
            # slope), climb at least that fast instead of waiting for an error
            if self.prev_target is not None and now > self.prev_target[0]:
                rate = (target - self.prev_target[1]) / (now - self.prev_target[0])
                self.target_rate = 0.7 * self.target_rate + 0.3 * rate
            self.prev_target = (now, target)
            ff = max(0.0, self.target_rate)
            vz = float(np.clip(self.gain * (target - tool.z) + ff, -self.max_down, self.max_up))
            if tool.z < target - self.clearance:
                vz = self.max_up  # a corner is (about to be) below the ground: get out
        # no surface data: hold the height (vz = 0)
        out.linear.z = vz
        self.pub.publish(out)
        st = Float32MultiArray()
        # [tool z, target tool z, highest surface seen, plane under the corners, vz]
        st.data = [float(tool.z), target, surface, plane_top, vz]
        self.state_pub.publish(st)


def main(args=None):
    rclpy.init(args=args)
    node = HeightKeeper()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
