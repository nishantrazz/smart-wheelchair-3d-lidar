#!/usr/bin/env python3
"""Drives the wheelchair through all three rooms of the hospital world (long-route test)."""
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

# (x, y, yaw_deg) in the map frame. Start is (-10, -5).
WAYPOINTS = [
    (-2.0, 2.0, 0.0),      # hall (through door 1)
    (4.0, -4.0, 0.0),      # room B2 (through door 2)
    (8.0, -2.0, 90.0),     # below door 3
    (8.0, 3.0, 0.0),       # room B1 (through door 3)
    (10.0, 4.5, 180.0),    # far corner
    (-10.0, -5.0, 0.0),    # all the way back
]


def make_pose(nav, x, y, yaw_deg):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = x, y
    yaw = math.radians(yaw_deg)
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


def main():
    rclpy.init()
    nav = BasicNavigator()
    nav.waitUntilNav2Active()
    for i, (x, y, yaw) in enumerate(WAYPOINTS, 1):
        nav.get_logger().info(f'Goal {i}/{len(WAYPOINTS)}: x={x} y={y} yaw={yaw}')
        nav.goToPose(make_pose(nav, x, y, yaw))
        while not nav.isTaskComplete():
            fb = nav.getFeedback()
            if fb:
                nav.get_logger().info(f'  remaining {fb.distance_remaining:.1f} m',
                                      throttle_duration_sec=3.0)
        res = nav.getResult()
        if res == TaskResult.SUCCEEDED:
            nav.get_logger().info('  reached')
        elif res == TaskResult.CANCELED:
            nav.get_logger().warn('  canceled')
            break
        else:
            nav.get_logger().error('  FAILED - continuing with next goal')
    nav.lifecycleShutdown()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
