#!/usr/bin/env python3
"""Run the trained CNN on the kinect image and command the arm reach speed
(Objective 2a). Publishes on /arm_mux/autoCommand: switch the arm mux to it to
let the network steer the arm while you drive the truck.

Classification (default): 3 classes like the recorder, and
    linear.x = lateral_speed * (P(away) - P(toward truck))
(linear.x of the arm IK moves the tool away from / toward the truck.)
i.e. full speed when the network is sure, slower when it hesitates (no zig-zag).
Regression (regression:=true): the network outputs linear.x directly.

Preprocessing must match training (pytorch_models_base/reader.py): BGR image
shrunk to 32x32 with INTER_AREA, float in [0, 1].
"""
import pytorch_models_base.venv_hack  # noqa: F401  (puts the torch venv on sys.path)
from pytorch_models_base.model import CNNModel

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
import torch

from shore_follower_arm.record import image_to_bgr

TOWARD, HOLD, AWAY = 0, 1, 2


class ArmShoreDrive(Node):
    def __init__(self):
        super().__init__('shore_follower_arm_drive')
        p = self.declare_parameter
        model_path = p('model', '').value
        self.regression = p('regression', False).value
        self.lateral_speed = p('lateral_speed', 0.7).value
        self.max_speed = p('max_speed', 1.0).value
        # constant outward push [m/s]: the network then settles with the tool
        # a bit past the line, further from the truck
        self.reach_bias = p('reach_bias', 0.0).value
        dropout = p('dropout', 0.5).value

        self.model = CNNModel(3, 1 if self.regression else 3, dropout)
        self.model.load_state_dict(torch.load(model_path, weights_only=True,
                                              map_location=torch.device('cpu')))
        self.model.eval()
        self.get_logger().info('Loaded %s (%s)' % (model_path,
                               'regression' if self.regression else '3 classes'))
        self.pub = self.create_publisher(Twist, '~/twist', 1)
        self.create_subscription(Image, '~/image', self.image_cb, qos_profile_sensor_data)

    def image_cb(self, msg):
        img = cv2.resize(image_to_bgr(msg), (32, 32), interpolation=cv2.INTER_AREA)
        x = torch.from_numpy(img.astype(np.float32).transpose(2, 0, 1)[None] / 255.0)
        with torch.no_grad():
            out = self.model(x)
        cmd = Twist()
        if self.regression:
            cmd.linear.x = float(out[0, 0])
        else:
            prob = torch.softmax(out, dim=1)[0].numpy()
            cmd.linear.x = float(self.lateral_speed * (prob[AWAY] - prob[TOWARD]))
            self.get_logger().debug('P(toward, hold, away) = %.2f %.2f %.2f'
                                    % (prob[TOWARD], prob[HOLD], prob[AWAY]))
        cmd.linear.x += self.reach_bias
        cmd.linear.x = max(-self.max_speed, min(self.max_speed, cmd.linear.x))
        if rclpy.ok():  # a frame can still be in flight while shutting down
            self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = ArmShoreDrive()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
