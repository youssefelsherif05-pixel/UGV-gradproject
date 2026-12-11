#!/usr/bin/env python3

import time

import rclpy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool


class PS5Control(Node):
    def __init__(self):
        super().__init__('ps5_control')
        self.declare_parameter('forward_speed', 0.35)
        self.declare_parameter('reverse_speed', 0.20)
        self.declare_parameter('turn_speed', 0.25)

        self.manual = False
        self.previous_triangle = False
        self.last_joy = None
        self.last_joy_time = 0.0
        self.last_nav = None
        self.last_nav_time = 0.0
        self.cancel_confirmed = True
        self.cancel_pending = False
        self.inspection_hold = False

        self.create_subscription(Bool, '/mission_view/hold', self.on_hold, 1)
        self.create_subscription(Joy, '/joy', self.on_joy, 10)
        self.create_subscription(Twist, '/cmd_vel_nav', self.on_nav, 10)
        self.command_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.mode_pub = self.create_publisher(Bool, '/manual_mode', 10)
        self.cancel_client = self.create_client(
            CancelGoal, '/navigate_to_pose/_action/cancel_goal')
        self.create_timer(0.05, self.tick)
        self.get_logger().info('Explore mode. Triangle toggles Manual mode.')

    def on_joy(self, msg):
        if len(msg.buttons) < 3 or len(msg.axes) < 6:
            return

        triangle = bool(msg.buttons[2])
        if triangle and not self.previous_triangle:
            if self.manual:
                self.manual = False
                self.last_nav = None
                self.cancel_confirmed = True
                self.command_pub.publish(Twist())
                self.mode_pub.publish(Bool(data=False))
                self.get_logger().info('Explore mode resumed')
            else:
                self.manual = True
                self.cancel_confirmed = False
                self.get_logger().info(
                    'Manual mode: canceling goal and pausing exploration')
                self.command_pub.publish(Twist())
                self.mode_pub.publish(Bool(data=True))

        self.previous_triangle = triangle
        self.last_joy = msg
        self.last_joy_time = time.monotonic()

    def on_hold(self, msg):
        if self.inspection_hold == msg.data:
            return
        self.inspection_hold = msg.data
        self.last_nav = None
        self.command_pub.publish(Twist())

    def on_nav(self, msg):
        self.last_nav = msg
        self.last_nav_time = time.monotonic()

    def on_cancel_response(self, future):
        self.cancel_pending = False
        try:
            response = future.result()
            if response.return_code == 0:
                self.cancel_confirmed = True
            else:
                self.get_logger().warn(
                    f'Nav2 cancellation returned {response.return_code}')
        except Exception as exc:
            self.get_logger().warn(f'Nav2 cancellation failed: {exc}')

    def tick(self):
        self.mode_pub.publish(Bool(data=self.manual))

        if self.manual and not self.cancel_confirmed:
            if not self.cancel_pending and self.cancel_client.service_is_ready():
                self.cancel_pending = True
                request = CancelGoal.Request()
                self.cancel_client.call_async(request).add_done_callback(
                    self.on_cancel_response)

        command = Twist()
        now = time.monotonic()

        if self.inspection_hold:
            self.command_pub.publish(command)
            return

        if self.manual:
            if self.last_joy is not None and now - self.last_joy_time < 0.5:
                axes = self.last_joy.axes
                r2 = max(0.0, min(1.0, (1.0 - axes[5]) / 2.0))
                l2 = max(0.0, min(1.0, (1.0 - axes[2]) / 2.0))
                command.linear.x = (
                    r2 * self.get_parameter('forward_speed').value
                    - l2 * self.get_parameter('reverse_speed').value
                )
                if abs(command.linear.x) > 0.01:
                    command.angular.z = (
                        axes[0] * self.get_parameter('turn_speed').value
                    )
        elif self.last_nav is not None and now - self.last_nav_time < 0.5:
            command = self.last_nav

        self.command_pub.publish(command)


def main():
    rclpy.init()
    node = PS5Control()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
