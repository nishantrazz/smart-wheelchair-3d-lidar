#!/usr/bin/env python3
"""Last-line safety filter:  /cmd_vel_smoothed  ->  /cmd_vel_safe.

Chain in v2:  Nav2 controller -> /cmd_vel_nav -> velocity_smoother -> /cmd_vel_smoothed
              -> safety_controller -> /cmd_vel_safe -> wheelchair

All distances are CLEARANCES measured from the edge of the chair body
(published by obstacle_detection), already combining 3D LiDAR and depth camera.
"""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32


class SafetyController(Node):

    def __init__(self):
        super().__init__('safety_controller')
        self.declare_parameter('input_topic', '/cmd_vel_smoothed')
        self.declare_parameter('front_stop', 0.30)
        self.declare_parameter('front_slow', 0.90)
        self.declare_parameter('rear_stop', 0.30)
        self.declare_parameter('turn_stop', 0.20)
        self.declare_parameter('sensor_timeout', 1.0)
        self.declare_parameter('command_timeout', 0.5)
        g = lambda n: self.get_parameter(n).value
        self.front_stop, self.front_slow = g('front_stop'), g('front_slow')
        self.rear_stop, self.turn_stop = g('rear_stop'), g('turn_stop')
        self.sensor_timeout, self.command_timeout = g('sensor_timeout'), g('command_timeout')

        self.dist = {k: None for k in ('front', 'rear', 'fl', 'fr')}
        self.stamp = {k: None for k in self.dist}
        self.last_cmd = Twist()
        self.last_cmd_time = None

        self.create_subscription(Twist, g('input_topic'), self.cmd_cb, 10)
        for key, topic in (('front', '/obstacle/front'), ('rear', '/obstacle/rear'),
                           ('fl', '/obstacle/front_left'), ('fr', '/obstacle/front_right')):
            self.create_subscription(Float32, topic,
                                     lambda m, k=key: self.dist_cb(k, m), 10)
        self.pub = self.create_publisher(Twist, '/cmd_vel_safe', 10)
        self.create_timer(0.05, self.step)
        self.get_logger().info(f'Safety controller v2 started, input={g("input_topic")}')

    def cmd_cb(self, msg):
        self.last_cmd = msg
        self.last_cmd_time = self.get_clock().now()

    def dist_cb(self, key, msg):
        self.dist[key] = float(msg.data)
        self.stamp[key] = self.get_clock().now()

    def age(self, t):
        return float('inf') if t is None else (self.get_clock().now() - t).nanoseconds / 1e9

    def step(self):
        out = Twist()
        if any(self.age(self.stamp[k]) > self.sensor_timeout for k in self.dist):
            self.get_logger().warning('obstacle data stale - STOP', throttle_duration_sec=2.0)
            self.pub.publish(out)
            return
        if self.last_cmd_time is None or self.age(self.last_cmd_time) > self.command_timeout:
            self.pub.publish(out)
            return
        if not all(math.isfinite(v) and v >= 0.0 for v in self.dist.values()):
            self.pub.publish(out)
            return

        v, w = self.last_cmd.linear.x, self.last_cmd.angular.z

        if v > 0.0:
            d = self.dist['front']
            if d <= self.front_stop:
                self.get_logger().warning(f'FORWARD BLOCKED ({d:.2f} m)', throttle_duration_sec=1.0)
            elif d < self.front_slow:
                scale = (d - self.front_stop) / (self.front_slow - self.front_stop)
                out.linear.x = v * max(0.2, scale)
            else:
                out.linear.x = v
        elif v < 0.0:
            if self.dist['rear'] <= self.rear_stop:
                self.get_logger().warning('REVERSE BLOCKED', throttle_duration_sec=1.0)
            else:
                out.linear.x = v

        if w > 0.0:
            if self.dist['fl'] <= self.turn_stop:
                self.get_logger().warning('LEFT TURN BLOCKED', throttle_duration_sec=1.0)
            else:
                out.angular.z = w
        elif w < 0.0:
            if self.dist['fr'] <= self.turn_stop:
                self.get_logger().warning('RIGHT TURN BLOCKED', throttle_duration_sec=1.0)
            else:
                out.angular.z = w
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = SafetyController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
