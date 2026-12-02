#!/usr/bin/env python3

# from random import getstate

# from prizm_interfaces.msg import HitechPosition
import rclpy
from rclpy.node import Node
from udp_msgs.msg import UdpPacket


class udpSender(Node):
    def __init__(self):
        super().__init__('udpSender')
        self.udp_pub = self.create_publisher(
            UdpPacket, '/udp_write', 10
        )

    def publish_packet(self, packet: UdpPacket):
        self.udp_pub.publish(packet)


def main(args=None):
    rclpy.init(args=args)

    udp = udpSender()

    packet = UdpPacket()
    packet.data = [0x50, 0x49, 0x4E, 0x47]

    udp.publish_packet(packet)

    rclpy.shutdown()


if __name__ == '__main__':
    main()
