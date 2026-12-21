#!/usr/bin/env python3

import argparse

from prizm_interfaces.msg import StreamSettings
from prizm_interfaces.srv import SetStreamRegisters
import rclpy
from rclpy.node import Node


class SetStream(Node):
    def __init__(self):
        super().__init__('set_streaming_params')
        self.service_caller = self.create_client(
            SetStreamRegisters, '/set_stream_params'
        )
        while not self.service_caller.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Service not avaialble, waiting for 1s')

    def call_service(self, servo_id, stream_time, addr_0=None, addr_1=None,
                     addr_2=None, addr_3=None):
        req = SetStreamRegisters.Request()
        stream_settings1 = StreamSettings()
        stream_settings1.servo_id = servo_id
        stream_settings1.stream_time = stream_time  # 1Hz
        stream_settings1.toggle = True
        # Position and Turn count
        stream_settings1.addr_0 = addr_0 if addr_0 is not None else None
        stream_settings1.addr_1 = addr_1 if addr_1 is not None else None
        stream_settings1.addr_2 = addr_2 if addr_2 is not None else None
        stream_settings1.addr_3 = addr_3 if addr_3 is not None else None

        # stream_settings2 = StreamSettings()
        # stream_settings2.servo_id = 0x63
        # stream_settings2.toggle = True
        # stream_settings2.stream_time = 10010  # 10Hz
        # stream_settings2.addr_0 = [0x0C, 0x18]  # Position and Turn count
        # stream_settings2.addr_1 = [0x10, 0x12]  # Torque and Voltage

        req.stream_settings = [stream_settings1]

        self.future = self.service_caller.call_async(req)
        rclpy.spin_until_future_complete(self, self.future)
        return self.future.result()


def main(args, ros_args=None):
    rclpy.init(args=ros_args)

    sid = args.servo_id
    addr_00 = args.addr_00 if args.addr_00 != 0x00 else None
    addr_01 = args.addr_01 if args.addr_10 != 0x00 else None
    addr_10 = args.addr_10 if args.addr_10 != 0x00 else None
    addr_11 = args.addr_11 if args.addr_11 != 0x00 else None
    addr_20 = args.addr_20 if args.addr_20 != 0x00 else None
    addr_21 = args.addr_21 if args.addr_21 != 0x00 else None
    addr_30 = args.addr_30 if args.addr_30 != 0x00 else None
    addr_31 = args.addr_31 if args.addr_31 != 0x00 else None
    stream_time = args.stream_time

    addr_0 = []
    if addr_00 is not None:
        addr_0.append(addr_00)
    if addr_01 is not None:
        addr_0.append(addr_01)

    addr_1 = []
    if addr_10 is not None:
        addr_1.append(addr_10)
    if addr_11 is not None:
        addr_1.append(addr_11)

    addr_2 = []
    if addr_20 is not None:
        addr_2.append(addr_20)
    if addr_21 is not None:
        addr_2.append(addr_21)

    addr_3 = []
    if addr_30 is not None:
        addr_3.append(addr_30)
    if addr_31 is not None:
        addr_3.append(addr_31)

    if len(addr_0) == 0:
        addr_0 = None
    if len(addr_1) == 0:
        addr_1 = None
    if len(addr_2) == 0:
        addr_2 = None
    if len(addr_3) == 0:
        addr_3 = None

    setStream = SetStream()

    setStream.call_service(sid, stream_time, addr_0, addr_1, addr_2, addr_3)
    rclpy.shutdown()


def parse_args():

    parser = argparse.ArgumentParser()
    parser.add_argument('--servo_id', '-sid', type=int,
                        help='servo id', default=0)
    parser.add_argument('--stream_time', '-st', type=int,
                        help='stream time', default=10010)
    parser.add_argument('--addr_00', '-a00', type=int,
                        help='streaming addr 0,0', default=0x0C)
    parser.add_argument('--addr_01', '-a01', type=int,
                        help='streaming addr 0,1', default=0x18)
    parser.add_argument('--addr_10', '-a10', type=int,
                        help='streaming addr 1,0', default=0x10)
    parser.add_argument('--addr_11', '-a11', type=int,
                        help='streaming addr 1,1', default=0x12)
    parser.add_argument('--addr_20', '-a20', type=int,
                        help='streaming addr 2,0', default=0x00)
    parser.add_argument('--addr_21', '-a21', type=int,
                        help='streaming addr 2,1', default=0x00)
    parser.add_argument('--addr_30', '-a30', type=int,
                        help='streaming addr 3,0', default=0x00)
    parser.add_argument('--addr_31', '-a31', type=int,
                        help='streaming addr 3,1', default=0x00)

    args = parser.parse_args()
    return args


if __name__ == '__main__':
    args = parse_args()
    main(args)
