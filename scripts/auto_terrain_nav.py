#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, Imu
from geometry_msgs.msg import Twist


class AutoTerrainNav(Node):
    def __init__(self):
        super().__init__("auto_terrain_nav")

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.scan_sub = self.create_subscription(LaserScan, "/scan", self.scan_callback, 10)
        self.imu_sub = self.create_subscription(Imu, "/imu/data", self.imu_callback, 10)

        self.front_min = float("inf")
        self.left_min = float("inf")
        self.right_min = float("inf")

        self.pitch = 0.0
        self.roll = 0.0

        self.safe_dist = 0.40
        self.cruise_speed = 0.18
        self.climb_speed_factor = 0.75
        self.pitch_threshold = 0.12

        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info("auto_terrain_nav node started.")

    def imu_callback(self, msg: Imu):
        q = msg.orientation
        sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        self.roll = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2.0 * (q.w * q.y - q.z * q.x)
        sinp = max(-1.0, min(1.0, sinp))
        self.pitch = math.asin(sinp)

    def scan_callback(self, msg: LaserScan):
        if not msg.ranges:
            return

        front_vals = []
        left_vals = []
        right_vals = []

        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r):
                continue
            if r < msg.range_min or r > msg.range_max:
                continue

            angle = msg.angle_min + i * msg.angle_increment
            angle = math.atan2(math.sin(angle), math.cos(angle))

            if abs(angle) <= 0.35:
                front_vals.append(r)
            elif 0.35 < angle <= 1.35:
                left_vals.append(r)
            elif -1.35 <= angle < -0.35:
                right_vals.append(r)

        self.front_min = min(front_vals) if front_vals else msg.range_max
        self.left_min = min(left_vals) if left_vals else msg.range_max
        self.right_min = min(right_vals) if right_vals else msg.range_max

    def control_loop(self):
        twist = Twist()

        is_tilted = (abs(self.pitch) > self.pitch_threshold) or (abs(self.roll) > 0.25)
        speed_scale = self.climb_speed_factor if is_tilted else 1.0

        if self.front_min > self.safe_dist:
            twist.linear.x = self.cruise_speed * speed_scale
            twist.angular.z = 0.0
        else:
            twist.linear.x = 0.04
            twist.angular.z = 0.45 if self.left_min >= self.right_min else -0.45

        self.cmd_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = AutoTerrainNav()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
