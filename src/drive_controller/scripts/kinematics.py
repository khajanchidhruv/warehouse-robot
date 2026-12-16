#!/usr/bin/env python3
"""base_kinematics: differential-drive inverse kinematics.

Subscribes: /cmd_vel (geometry_msgs/Twist)  -> v (linear.x), omega (angular.z)
Publishes:  /wheel_velocity_controller/commands (std_msgs/Float64MultiArray)
            -> [left wheel rad/s, right wheel rad/s]
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray


class BaseKinematics(Node):
    def __init__(self):
        super().__init__('base_kinematics')

        # Defaults match mobile_robot/urdf/mobile_base.xacro:
        #   wheel_radius     = 0.10 m
        #   wheel_separation = 2 * (base_width/2 + wheel_length/2) = 2 * (0.15 + 0.025) = 0.35 m
        # Override at launch if the URDF changes:
        #   --ros-args -p wheel_radius:=0.10 -p wheel_separation:=0.35
        self.r = self.declare_parameter('wheel_radius', 0.10).value       # metres
        self.L = self.declare_parameter('wheel_separation', 0.35).value   # metres

        self.sub = self.create_subscription(Twist, 'cmd_vel', self.on_cmd_vel, 10)
        self.pub = self.create_publisher(
            Float64MultiArray, '/wheel_velocity_controller/commands', 10)

        self.get_logger().info(
            f'base_kinematics ready: r={self.r} m, L={self.L} m')

    def on_cmd_vel(self, msg):
        v = msg.linear.x    # forward speed (m/s)
        w = msg.angular.z   # turning speed (rad/s)

        # Block 9: split "forward + turn" into each wheel's ground speed (m/s)
        v_right = v + w * self.L / 2.0
        v_left = v - w * self.L / 2.0

        # Block 10: ground speed (m/s) -> wheel spin (rad/s)
        out = Float64MultiArray()
        out.data = [v_left / self.r, v_right / self.r]   # order must match controller YAML joints
        self.pub.publish(out)


def main():
    rclpy.init()
    node = BaseKinematics()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()