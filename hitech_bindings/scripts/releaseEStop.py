#!/usr/bin/env python3
import argparse
import time

from prizm_interfaces.srv import ReleaseEStop
import rclpy
from rclpy.node import Node


class ReleaseEstop(Node):
    def __init__(self):
        super().__init__('set_streaming_params')
        self.service_caller = self.create_client(
            ReleaseEStop, '/release_e_stop'
        )
        while not self.service_caller.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Service not avaialble, waiting for 1s')

    def call_service(self, servo_id: int):
        req = ReleaseEStop.Request()
        req.size = 1
        req.servo_id = [servo_id]

        self.future = self.service_caller.call_async(req)
        rclpy.spin_until_future_complete(self, self.future)
        return self.future.result()


def main(args, ros_args=None):
    rclpy.init(args=ros_args)
    sid = int(args.servo_id)
    releaseEstop = ReleaseEstop()

    releaseEstop.call_service(servo_id=sid)
    time.sleep(1)
    releaseEstop.call_service(servo_id=sid)
    rclpy.shutdown()


def parse_args():

    parser = argparse.ArgumentParser()
    parser.add_argument('--servo_id', '-sid', type=int, help='servo id', default=0)

    args = parser.parse_args()
    return args


if __name__ == '__main__':
    args = parse_args()
    main(args)
