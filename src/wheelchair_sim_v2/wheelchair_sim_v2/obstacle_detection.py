#!/usr/bin/env python3
"""Obstacle clearance from the 3D LiDAR (as /scan) and the depth camera (/camera/points).

Both sensors are converted to points in the base_footprint frame (origin = drive axle,
x forward, y left). For every point we compute its distance to the CHAIR BODY BOX, so the
published numbers are real clearances from the chair's edge, not distances from a sensor.

Published (std_msgs/Float32, metres, 20 Hz):
  /obstacle/front /obstacle/rear /obstacle/left /obstacle/right
  /obstacle/front_left /obstacle/front_right

Fail-safe: if a required sensor is silent for `sensor_timeout` seconds, ALL clearances
are published as 0.0 so the safety controller stops the chair.
"""
import math

import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2

from std_msgs.msg import Float32

import tf2_ros

SECTORS = ('front', 'rear', 'left', 'right', 'front_left', 'front_right')


# ----------------------------------------------------------------------------
# Pure functions (no ROS) - easy to unit test
# ----------------------------------------------------------------------------
def sector_clearances(x, y, box_front, box_rear, half_width, margin, max_d):
    """Clearance (m) from the chair box to the nearest point in each sector."""
    out = {k: max_d for k in SECTORS}
    if x.size == 0:
        return out
    dx = np.maximum(np.maximum(box_rear - x, x - box_front), 0.0)
    dy = np.maximum(np.abs(y) - half_width, 0.0)
    d = np.hypot(dx, dy)

    masks = {
        'front': (x > box_front) & (np.abs(y) <= half_width + margin),
        'rear': (x < box_rear) & (np.abs(y) <= half_width + margin),
        'left': (y > half_width) & (x >= box_rear) & (x <= box_front),
        'right': (y < -half_width) & (x >= box_rear) & (x <= box_front),
        'front_left': (y > 0.0) & (x > 0.0),     # area the nose sweeps when turning left
        'front_right': (y < 0.0) & (x > 0.0),
    }
    for key, m in masks.items():
        if m.any():
            out[key] = float(min(d[m].min(), max_d))
    return out


def quat_to_matrix(qx, qy, qz, qw):
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw) or 1.0
    qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]])

def cloud_xyz(msg, stride=1):
    """Read valid XYZ points from PointCloud2."""

    try:
        points = point_cloud2.read_points(
            msg,
            field_names=('x', 'y', 'z'),
            skip_nans=True
        )

        if isinstance(points, np.ndarray):
            pts = np.column_stack((
                points['x'],
                points['y'],
                points['z']
            ))
        else:
            pts = np.asarray(list(points), dtype=np.float64)

        if pts.size == 0:
            return np.empty((0, 3), dtype=np.float64)

        pts = pts.reshape(-1, 3)

        if stride > 1:
            pts = pts[::stride]

        return pts[np.isfinite(pts).all(axis=1)]

    except (ValueError, KeyError, TypeError) as exc:
        return np.empty((0, 3), dtype=np.float64)

def scan_points_base(ranges, angle_min, angle_inc,range_min, range_max, lidar_x, lidar_y):
    """LaserScan (sensor yaw = 0) -> x,y in base_footprint."""
    r = np.asarray(ranges, dtype=np.float64)
    a = angle_min + np.arange(r.size) * angle_inc
    ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    return lidar_x + r[ok] * np.cos(a[ok]), lidar_y + r[ok] * np.sin(a[ok])



# ----------------------------------------------------------------------------
class ObstacleDetection(Node):

    def __init__(self):
        super().__init__('obstacle_detection')
        # chair body box, relative to base_footprint (drive axle)
        self.declare_parameter('box_front', 0.525)
        self.declare_parameter('box_rear', -0.15)
        self.declare_parameter('box_half_width', 0.33)
        self.declare_parameter('corridor_margin', 0.15)
        # LiDAR position relative to the axle (yaw 0)
        self.declare_parameter('lidar_x', -0.07)
        self.declare_parameter('lidar_y', 0.0)
        self.declare_parameter('use_camera', True)
        self.declare_parameter('camera_stride', 2)
        self.declare_parameter('min_height', 0.05)    # ignore the floor
        self.declare_parameter('max_height', 1.6)     # ignore the ceiling
        self.declare_parameter('sensor_timeout', 1.0)
        self.declare_parameter('max_distance', 12.0)
        g = lambda n: self.get_parameter(n).value
        self.box_front, self.box_rear = g('box_front'), g('box_rear')
        self.half_width, self.margin = g('box_half_width'), g('corridor_margin')
        self.lidar_x, self.lidar_y = g('lidar_x'), g('lidar_y')
        self.use_camera, self.stride = g('use_camera'), int(g('camera_stride'))
        self.min_h, self.max_h = g('min_height'), g('max_height')
        self.timeout, self.max_d = g('sensor_timeout'), g('max_distance')

        self.lidar_c = {k: self.max_d for k in SECTORS}
        self.cam_c = {k: self.max_d for k in SECTORS}
        self.lidar_stamp = None
        self.cam_stamp = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # LiDAR subscription with sensor-data QoS
        self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_cb,
            qos_profile_sensor_data
        )

        # Camera subscription with sensor-data QoS
        if self.use_camera:
            self.create_subscription(
                PointCloud2,
                '/camera/points',
                self.cam_cb,
                qos_profile_sensor_data
            )

        self.pubs = {
            k: self.create_publisher(
                Float32, f'/obstacle/{k}', 10
            )
            for k in SECTORS
        }
        
        self.create_timer(0.05, self.tick)
        self.get_logger().info(
            f'Obstacle detection started (3D LiDAR scan + depth camera={self.use_camera})')

    def age(self, t):
        return float('inf') if t is None else (self.get_clock().now() - t).nanoseconds / 1e9

    def scan_cb(self, msg):
        x, y = scan_points_base(msg.ranges, msg.angle_min, msg.angle_increment,
                                msg.range_min, msg.range_max, self.lidar_x, self.lidar_y)
        self.lidar_c = sector_clearances(x, y, self.box_front, self.box_rear,
                                         self.half_width, self.margin, self.max_d)
        self.lidar_stamp = self.get_clock().now()

    def cam_cb(self, msg):
        try:
            sensor_time = Time.from_msg(msg.header.stamp)

            tf = self.tf_buffer.lookup_transform(
                'base_footprint',
                msg.header.frame_id,
                sensor_time
            )

        except Exception as exc:
            self.get_logger().warning(
                f'Camera TF not ready: {exc}',
                throttle_duration_sec=5.0
            )
            return

        q = tf.transform.rotation
        t = tf.transform.translation

        R = quat_to_matrix(q.x, q.y, q.z, q.w)

        pts = cloud_xyz(msg, self.stride)

        if pts.size:
            pts = pts @ R.T + np.array([t.x, t.y, t.z])

            keep = (
                (pts[:, 2] >= self.min_h) &
                (pts[:, 2] <= self.max_h)
            )

            pts = pts[keep]

        if pts.size:
            self.cam_c = sector_clearances(
                pts[:, 0],
                pts[:, 1],
                self.box_front,
                self.box_rear,
                self.half_width,
                self.margin,
                self.max_d
            )
        else:
            self.cam_c = {
                k: self.max_d for k in SECTORS
            }

        self.cam_stamp = self.get_clock().now()
        
    def tick(self):
        lidar_ok = self.age(self.lidar_stamp) <= self.timeout
        cam_ok = (not self.use_camera) or self.age(self.cam_stamp) <= self.timeout
        if not (lidar_ok and cam_ok):
            self.get_logger().warning(
                f'sensor data missing (lidar_ok={lidar_ok}, camera_ok={cam_ok}) - clearances = 0',
                throttle_duration_sec=2.0)
            vals = {k: 0.0 for k in SECTORS}
        elif self.use_camera:
            vals = {k: min(self.lidar_c[k], self.cam_c[k]) for k in SECTORS}
        else:
            vals = dict(self.lidar_c)
        for k, v in vals.items():
            self.pubs[k].publish(Float32(data=float(v)))
        self.get_logger().info(
            ' '.join(f'{k}={v:.2f}' for k, v in vals.items()), throttle_duration_sec=2.0)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDetection()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
