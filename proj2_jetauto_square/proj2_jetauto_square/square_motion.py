#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math
import time


def yaw_from_quat(q):
    # extract yaw (z-axis rotation) from quaternion
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class SquareMotion(Node):
    def __init__(self):
        super().__init__('square_motion')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.sub = self.create_subscription(
            Odometry, '/model/jetauto/odometry', self.odom_cb, 10)
        self.x = None
        self.y = None
        self.yaw = None
        self.lin = 0.2
        self.ang = 0.5

    def odom_cb(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = yaw_from_quat(msg.pose.pose.orientation)

    def wait_for_odom(self):
        self.get_logger().info('Waiting for odometry...')
        while rclpy.ok() and self.x is None:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().info('Odometry ready.')

    def publish(self, x=0.0, y=0.0, yaw=0.0):
        msg = Twist()
        msg.linear.x = float(x)
        msg.linear.y = float(y)
        msg.angular.z = float(yaw)
        self.pub.publish(msg)

    def stop(self, pause=0.4):
        self.publish(0.0, 0.0, 0.0)
        t_end = time.time() + pause
        while rclpy.ok() and time.time() < t_end:
            self.publish(0.0, 0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.02)

    def drive_distance(self, vx=0.0, vy=0.0, distance=1.0):
        """Drive with body-frame velocity (vx, vy) until traveled `distance` meters."""
        x0, y0 = self.x, self.y
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)
            traveled = math.hypot(self.x - x0, self.y - y0)
            if traveled >= distance:
                break
            self.publish(x=vx, y=vy, yaw=0.0)
        self.stop()

    def rotate_angle(self, target_deg=90.0, direction=-1):
        """Rotate by target_deg (direction: -1 clockwise, +1 ccw) using odom yaw."""
        target_rad = math.radians(target_deg)
        yaw0 = self.yaw
        accumulated = 0.0
        prev = yaw0
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)
            d = self.yaw - prev
            # normalize to [-pi, pi]
            while d > math.pi:
                d -= 2 * math.pi
            while d < -math.pi:
                d += 2 * math.pi
            accumulated += abs(d)
            prev = self.yaw
            if accumulated >= target_rad:
                break
            self.publish(yaw=direction * self.ang)
        self.stop()

    def run_pattern(self, repeats=2):
        for i in range(repeats):
            self.get_logger().info(f'=== Pattern {i+1} ===')

            self.get_logger().info('1. Forward 1 m')
            self.drive_distance(vx=self.lin, distance=1.0)

            self.get_logger().info('2. Strafe left 1 m (no heading change)')
            self.drive_distance(vy=self.lin, distance=1.0)

            self.get_logger().info('3. Rotate clockwise 90 deg')
            self.rotate_angle(90.0, direction=-1)

            self.get_logger().info('4. Strafe right 1 m')
            self.drive_distance(vy=-self.lin, distance=1.0)

            self.get_logger().info('5. Return: forward 1 m then rotate back 90 deg')
            self.drive_distance(vx=self.lin, distance=1.0)
            self.rotate_angle(90.0, direction=1)

        self.stop()
        self.get_logger().info('All motion complete')


def main():
    rclpy.init()
    node = SquareMotion()
    node.wait_for_odom()
    input('Press Enter to start the pattern...')
    try:
        node.run_pattern(repeats=2)
    except KeyboardInterrupt:
        node.stop()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
