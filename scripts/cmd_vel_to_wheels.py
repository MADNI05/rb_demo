#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64


class CmdVelToWheels(Node):
    def __init__(self):
        super().__init__("cmd_vel_to_wheels")

        self.wheel_radius = 0.0335
        self.track_half = 0.113

        self.left_joints = [
            "left_rear_wheel_joint",
            "left_mid_wheel_joint",
            "left_front_wheel_joint",
        ]
        self.right_joints = [
            "right_rear_wheel_joint",
            "right_mid_wheel_joint",
            "right_front_wheel_joint",
        ]

        self.pubs = {}
        for joint in self.left_joints + self.right_joints:
            topic = f"/model/rb_demo/joint/{joint}/cmd_vel"
            self.pubs[joint] = self.create_publisher(Float64, topic, 10)

        self.sub = self.create_subscription(
            Twist, "/cmd_vel", self.cmd_vel_callback, 10
        )
        self.get_logger().info("cmd_vel_to_wheels node started.")

    def cmd_vel_callback(self, msg: Twist):
        v = msg.linear.x
        w = msg.angular.z

        w_left = (v - w * self.track_half) / self.wheel_radius
        w_right = (v + w * self.track_half) / self.wheel_radius

        for joint in self.left_joints:
            out = Float64()
            out.data = float(w_left)
            self.pubs[joint].publish(out)

        for joint in self.right_joints:
            out = Float64()
            out.data = float(w_right)
            self.pubs[joint].publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelToWheels()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
