#!/usr/bin/env python3
"""Record (kinect image, arm reach command) pairs while a human keeps the
tool above the grey/earth interface (Objective 2a, imitation learning).

Same idea as Project2's shore_follower_observe, adapted to the arm:
  * image  : /vrep/kision/image (the kinect on the tool, looking down)
  * label  : the arm *reach* velocity linear.x from the joystick. Measured
             in the sim, the arm IK's linear.x moves the tool away from /
             toward the truck and linear.y slides it along the truck (the
             assignment text has the two swapped).
             0 = move toward the truck (x < -threshold)
             1 = hold                  (|x| <= threshold)
             2 = move away from truck  (x > +threshold)
  * motion : an image is kept only when the tool moved >= min_displacement in
             the world (no duplicates while stopped).

Output (same format as Project2, read by pytorch_models_base):
  <out_dir>/0000/0000.png ...     native 128x128 kinect images
  <out_dir>/labels.txt            "0000/0000.png <class> <linear.x>"
The third column lets you also train a regression (--loss_func huber).

Unlike the Project2 recorder, an existing labels.txt is NOT wiped: recording
continues where it stopped, so several sessions can fill the same folder.
"""
import math
import os

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image, Joy
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

LABEL_NAMES = ['toward truck', 'hold', 'away']


def image_to_bgr(msg):
    """sensor_msgs/Image (rgb8 or bgr8) -> OpenCV BGR array, without cv_bridge."""
    a = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    a = a.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    return cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else a.copy()


class ArmShoreRecord(Node):
    def __init__(self):
        super().__init__('shore_follower_arm_record')
        p = self.declare_parameter
        self.out_dir = os.path.expanduser(p('out_dir', '.').value)
        self.threshold = p('label_threshold', 0.15).value       # m/s of linear.x
        self.min_disp = p('min_displacement', 0.15).value       # m of tool motion
        self.max_per_label = p('max_image_per_type', 1500).value
        self.max_age = p('max_command_age', 0.3).value          # s
        self.toggle_button = p('toggle_button', 3).value
        self.world_frame = p('world_frame', 'world').value
        self.tool_frame = p('tool_frame', 'VSV/Tool').value
        self.recording = p('start_recording', True).value

        os.makedirs(self.out_dir, exist_ok=True)
        self.label_file = os.path.join(self.out_dir, 'labels.txt')
        self.counts = [0, 0, 0]
        self.n = 0
        if os.path.exists(self.label_file):
            with open(self.label_file) as f:
                for line in f:
                    parts = line.split()
                    if len(parts) >= 2:
                        self.counts[int(parts[1])] += 1
                        self.n += 1
        self.get_logger().info('Recording into %s (%d images already there: %s)'
                               % (self.out_dir, self.n, self._counts_str()))

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.last_cmd = None
        self.last_cmd_time = -1e9
        self.last_pos = None
        self.last_toggle = -1e9

        self.create_subscription(Twist, '~/twist', self.twist_cb, 1)
        self.create_subscription(Joy, '~/joy', self.joy_cb, 1)
        self.create_subscription(Image, '~/image', self.image_cb, qos_profile_sensor_data)
        self.get_logger().info('Recording is %s. Button %d toggles it.'
                               % ('ON' if self.recording else 'OFF', self.toggle_button))

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _counts_str(self):
        return ', '.join('%s=%d' % (n, c) for n, c in zip(LABEL_NAMES, self.counts))

    def joy_cb(self, msg):
        if self.toggle_button < len(msg.buttons) and msg.buttons[self.toggle_button]:
            if self.now() - self.last_toggle < 0.5:
                return  # button bounce / held down
            self.last_toggle = self.now()
            self.recording = not self.recording
            self.get_logger().info('Recording %s' % ('STARTED' if self.recording else 'PAUSED'))

    def twist_cb(self, msg):
        self.last_cmd = msg
        self.last_cmd_time = self.now()

    def image_cb(self, msg):
        if not self.recording or self.last_cmd is None:
            return
        # teleop_geom only publishes in arm velocity mode (blue button): no
        # fresh command means the operator is not steering the arm.
        if self.now() - self.last_cmd_time > self.max_age:
            return
        try:
            t = self.tf_buffer.lookup_transform(self.world_frame, self.tool_frame, Time())
        except TransformException as e:
            self.get_logger().warn('No tool pose: %s' % e, throttle_duration_sec=5.0)
            return
        pos = (t.transform.translation.x, t.transform.translation.y)
        if self.last_pos is not None and math.dist(pos, self.last_pos) < self.min_disp:
            return
        self.last_pos = pos

        v = self.last_cmd.linear.x
        label = 0 if v < -self.threshold else (2 if v > self.threshold else 1)
        if self.counts[label] >= self.max_per_label:
            return
        sub = '%04d' % (self.n // 1000)
        name = '%s/%04d.png' % (sub, self.n % 1000)
        os.makedirs(os.path.join(self.out_dir, sub), exist_ok=True)
        cv2.imwrite(os.path.join(self.out_dir, name), image_to_bgr(msg))
        with open(self.label_file, 'a') as f:
            f.write('%s %d %.4f\n' % (name, label, v))
        self.counts[label] += 1
        self.n += 1
        if self.n % 25 == 0:
            self.get_logger().info('%d images: %s' % (self.n, self._counts_str()))


def main(args=None):
    rclpy.init(args=args)
    node = ArmShoreRecord()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
