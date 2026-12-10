#!/usr/bin/env python3

# from random import getstate

import argparse

from prizm_interfaces.srv import SetHitechAngle
import rclpy
from rclpy.node import Node

# from prizm_interfaces.msg import HitechAngle


class GetStatus(Node):
    def __init__(self):
        super().__init__('setAngles')
        # self.publisher = self.create_publisher(DynamixelPosArr, "servo_pos", 10)
        self.service_caller = self.create_client(
            SetHitechAngle, '/set_angle')
        self.ids = 0
        while not self.service_caller.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service not available, waiting again...')

    def call_service(self, angle, turn, servo_id):
        req = SetHitechAngle.Request()
        req.hitech_angle.size = 1
        req.hitech_angle.motor_angle = [angle]
        req.hitech_angle.motor_id = [servo_id]
        req.hitech_angle.motor_turn = [turn]

        self.future = self.service_caller.call_async(req)
        rclpy.spin_until_future_complete(self, self.future)
        return self.future.result()


def main(args, ros_args=None):
    rclpy.init(args=ros_args)

    angle = args.angle
    turn = args.turn
    sid = args.servo_id

    getStatus = GetStatus()

    # ids = [0]

    getStatus.call_service(angle, turn, sid)
    # response = getStatus.call_service()
    # getStatus.print_results(response)

    rclpy.shutdown()


def parse_args():

    parser = argparse.ArgumentParser()
    parser.add_argument('--angle', '-a', type=int, help='target angle in hex form', default=4095)
    parser.add_argument('--turn', '-t', type=int, help='target turn', default=0)
    parser.add_argument('--servo_id', '-sid', type=int, help='servo id', default=0)
    parser.add_argument('--can_id', '-cid', type=int, help='can id', default=0)

    args = parser.parse_args()
    return args


if __name__ == '__main__':
    args = parse_args()
    main(args)
