#!/usr/bin/env python3
"""Une el LIDAR delantero y el trasero en un único /scan de 360° alrededor de base_footprint."""

import math

import message_filters
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data as SENSOR_QOS
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

NUM_RAYS = 720
ANGLE_MIN = -math.pi
ANGLE_STEP = 2.0 * math.pi / NUM_RAYS
# El gpu_lidar de Gazebo cubre los 270° con cámaras de 90°: en los rayos de las uniones a veces da
# una distancia demasiado corta que marca obstáculos falsos, así que se ponen a inf.
SEAM_ANGLES = [math.radians(d) for d in (-135.0, -45.0, 45.0, 135.0)]


def latest_stamp(a, b):
    return max(a, b, key=lambda t: (t.sec, t.nanosec))


class ScanMerger(Node):
    def __init__(self):
        super().__init__("scan_merger")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.lidar_poses = {}   # frame -> (x, y, yaw) en el robot; los lidar no se mueven
        self.scan_pub = self.create_publisher(
            LaserScan, "/scan", QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))

        for name in ("front", "rear"):
            clean_pub = self.create_publisher(LaserScan, f"/scan/{name}", SENSOR_QOS)
            self.create_subscription(LaserScan, f"/scan/{name}_raw",
                                     lambda scan, pub=clean_pub: self.remove_seams(scan, pub), SENSOR_QOS)

        clean_subs = [message_filters.Subscriber(self, LaserScan, f"/scan/{name}", qos_profile=SENSOR_QOS)
                      for name in ("front", "rear")]
        self.sync = message_filters.ApproximateTimeSynchronizer(clean_subs, queue_size=10, slop=0.1)
        self.sync.registerCallback(self.merge)

    @staticmethod
    def remove_seams(scan: LaserScan, pub) -> None:
        ranges = list(scan.ranges)
        for angle in SEAM_ANGLES:
            i = round((angle - scan.angle_min) / scan.angle_increment)
            if 0 <= i < len(ranges):
                ranges[i] = math.inf
        scan.ranges = ranges
        pub.publish(scan)

    def lidar_pose(self, frame: str):
        if frame not in self.lidar_poses:
            try:
                tf = self.tf_buffer.lookup_transform("base_footprint", frame, Time()).transform
            except TransformException as e:
                self.get_logger().warning(f"Todavía no hay TF para {frame}: {e}", throttle_duration_sec=2.0)
                return None
            q = tf.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            self.lidar_poses[frame] = (tf.translation.x, tf.translation.y, yaw)
        return self.lidar_poses[frame]

    def merge(self, front: LaserScan, rear: LaserScan) -> None:
        scans = (front, rear)
        poses = [self.lidar_pose(scan.header.frame_id) for scan in scans]
        if None in poses:
            return
        range_min = max(front.range_min, rear.range_min)
        range_max = min(front.range_max, rear.range_max)
        ranges = [math.inf] * NUM_RAYS

        # Ver memoria, apartado 3.1.
        # Cada punto se pasa a base_footprint y se guarda en el rayo de su ángulo (gana el más cercano).
        for scan, (lidar_x, lidar_y, lidar_yaw) in zip(scans, poses):
            for i, dist in enumerate(scan.ranges):
                if not (math.isfinite(dist) and range_min <= dist <= range_max):
                    continue
                angle = scan.angle_min + i * scan.angle_increment + lidar_yaw
                x = lidar_x + dist * math.cos(angle)
                y = lidar_y + dist * math.sin(angle)
                r = math.hypot(x, y)
                if not range_min <= r <= range_max:
                    continue
                ray = round((math.atan2(y, x) - ANGLE_MIN) / ANGLE_STEP) % NUM_RAYS
                ranges[ray] = min(ranges[ray], r)

        out = LaserScan()
        out.header.stamp = latest_stamp(front.header.stamp, rear.header.stamp)
        out.header.frame_id = "base_footprint"
        out.angle_min = ANGLE_MIN
        out.angle_max = ANGLE_MIN + (NUM_RAYS - 1) * ANGLE_STEP
        out.angle_increment = ANGLE_STEP
        out.scan_time = max(front.scan_time, rear.scan_time)
        out.range_min = range_min
        out.range_max = range_max
        out.ranges = ranges
        self.scan_pub.publish(out)


def main():
    rclpy.init()
    node = ScanMerger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
