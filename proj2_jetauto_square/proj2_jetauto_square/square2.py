#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import time


class SquareMotion(Node):
    def __init__(self):
        super().__init__('square2')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.lin = 0.2
        self.ang = 0.5
        self.turn_scale = 1.0
        self.rate_hz = 50.0

    def move(self, x=0.0, y=0.0, yaw=0.0, duration=0.0):
        msg = Twist()
        msg.linear.x = float(x); msg.linear.y = float(y); msg.angular.z = float(yaw)
        n = int(duration * self.rate_hz); period = 1.0 / self.rate_hz
        for _ in range(n):
            if not rclpy.ok(): break
            self.pub.publish(msg); time.sleep(period)

    def stop(self, duration=0.6):
        msg = Twist(); n = int(duration * self.rate_hz); period = 1.0 / self.rate_hz
        for _ in range(n):
            self.pub.publish(msg); time.sleep(period)

    def run_pattern(self, repeats=2):
        t_fwd = 1.0 / self.lin
        t_turn = (3.14159 / 2) / self.ang * self.turn_scale
        for i in range(repeats):
            self.get_logger().info(f'=== Pattern {i+1} ===')
            self.get_logger().info('1. Forward ~1 m'); self.move(x=self.lin, duration=t_fwd); self.stop()
            self.get_logger().info('2. Strafe left ~1 m'); self.move(y=self.lin, duration=t_fwd); self.stop()
            self.get_logger().info('3. Rotate CW ~90 deg'); self.move(yaw=-self.ang, duration=t_turn); self.stop()
            self.get_logger().info('4. Strafe right ~1 m'); self.move(y=-self.lin, duration=t_fwd); self.stop()
            self.get_logger().info('5. Return'); self.move(x=self.lin, duration=t_fwd); self.stop()
            self.move(yaw=self.ang, duration=t_turn); self.stop()
        self.stop()
        self.get_logger().info('All motion complete')


def main():
    rclpy.init()
    node = SquareMotion()
    input('Press Enter to start...')
    try:
        node.run_pattern(repeats=2)
    except KeyboardInterrupt:
        node.stop()
    finally:
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
