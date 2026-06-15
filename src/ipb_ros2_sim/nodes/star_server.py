#!/usr/bin/env python3
'''
Star Server is a centralised server to coordinate between robots and assign
them goals and tasks
'''

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

class StarServer(Node):
    def __init__(self):
        super().__init__('star_server')
        self.subscription = self.create_subscription(
            LaserScan,
            '/TT_robot0/lidar_2d',
            self.listener_callback,
            10)
        self.subscription

    def listener_callback(self, msg):
        self.get_logger().info('Ranges: "%s"' % msg.ranges)
        self.get_logger().info('Intensities: "%s"' % msg.intensities)

def main(args=None):
    rclpy.init(args=args)

    star_server = StarServer()

    rclpy.spin(star_server)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    star_server.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
