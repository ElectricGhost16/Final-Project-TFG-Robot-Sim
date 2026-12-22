#!/usr/bin/env python3
import math
from collections import deque
from typing import NamedTuple

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=5)

MAX_DIST = 2.5
MAX_ANGLE = math.radians(40)
MAX_V, MAX_W = 0.2, 0.3
MIN_SHIFT, MIN_TURN = 0.05, math.radians(2)
MAX_SHIFT, MAX_TURN = 1.0, math.radians(15)
CONFIRM_TIME = 1.0
PERIOD = 2.5


class Meas(NamedTuple):
    stamp: Time
    marker: int
    x: float
    y: float
    yaw: float


def normalize_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quaternion(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


class ArucoLocalizer(Node):
    def __init__(self):
        super().__init__("aruco_localizer")
        path = self.declare_parameter("markers_file", "").value
        self.auto = self.declare_parameter("continuous", True).value
        # Retraso de la imagen (solo en el robot real)
        self.latency = Duration(seconds=self.declare_parameter("latency", 0.0).value)

        with open(path) as f:
            self.markers = {int(k): v for k, v in yaml.safe_load(f)["markers"].items()}

        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.cam_off = None
        self.v = self.w = 0.0
        self.last = -1e9
        self.hist = deque(maxlen=50)

        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, "initialpose", 1)
        self.create_subscription(PoseStamped, "aruco/camera_pose", self.on_marker, QOS)
        self.create_subscription(Odometry, "odom", self.on_odom, QOS)
        self.create_service(Trigger, "~/correct", self.on_correct)
        self.get_logger().info(f"{len(self.markers)} marcadores cargados, corrección automática {'activada' if self.auto else 'desactivada'}.")

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_odom(self, msg):
        tw = msg.twist.twist
        self.v = math.hypot(tw.linear.x, tw.linear.y)
        self.w = abs(tw.angular.z)

    def robot_pose(self, idx, msg):
        marker = self.markers[idx]
        p, q = msg.pose.position, msg.pose.orientation
        # Pose del robot a partir del marcador. Ver memoria, apartado 4.2.
        look = math.atan2(2 * (q.x * q.z + q.y * q.w), -(1 - 2 * (q.x ** 2 + q.y ** 2)))
        facing = math.radians(marker["yaw"])
        cam_x = marker["x"] + p.z * math.cos(facing) - p.x * math.sin(facing)
        cam_y = marker["y"] + p.z * math.sin(facing) + p.x * math.cos(facing)
        yaw = normalize_angle(facing + math.pi - look)
        dx, dy = self.cam_off
        return (cam_x - dx * math.cos(yaw) + dy * math.sin(yaw),
                cam_y - dx * math.sin(yaw) - dy * math.cos(yaw),
                yaw)

    def on_marker(self, msg):
        idx = int(msg.header.frame_id.removeprefix("aruco_"))
        p = msg.pose.position
        if idx not in self.markers or math.hypot(p.x, p.z) > MAX_DIST or abs(math.atan2(p.x, p.z)) > MAX_ANGLE:
            return
        if self.cam_off is None:
            try:
                t = self.tf_buf.lookup_transform("base_footprint", "camera_link", Time()).transform.translation
            except TransformException:
                return
            self.cam_off = (t.x, t.y)

        # Se compara con AMCL en el momento de la foto
        m = Meas(Time.from_msg(msg.header.stamp) - self.latency, idx, *self.robot_pose(idx, msg))
        self.hist.append(m)

        if not self.auto or self.v > MAX_V or self.w > MAX_W or self.now() - self.last < PERIOD:
            return
        if (diff := self.diff(m)) and (diff[0] >= MIN_SHIFT or abs(diff[1]) >= MIN_TURN):
            self.correct(m, *diff)
    #La imagen va con lag asi que se usa la TF del momento de la imagen y no la actual 
    def diff(self, m):
        try:
            t = self.tf_buf.lookup_transform("map", "base_footprint", m.stamp, Duration(seconds=0.1)).transform
        except TransformException as e:
            self.get_logger().warning(f"No hay map -> base_footprint en el instante de la imagen: {e}", throttle_duration_sec=5.0)
            return None
        return (math.hypot(m.x - t.translation.x, m.y - t.translation.y),
                normalize_angle(m.yaw - yaw_from_quaternion(t.rotation)))

    def correct(self, m, shift, turn):
        if (shift > MAX_SHIFT or abs(turn) > MAX_TURN) and not self.confirmed(m):
            txt = f"ArUco {m.marker}: corrección de {shift:.2f} m, {math.degrees(turn):.1f}° rechazada (demasiado grande)."
            self.get_logger().warning(txt, throttle_duration_sec=2.0)
            return False, txt

        msg = PoseWithCovarianceStamped()
        msg.header.stamp = m.stamp.to_msg()
        msg.header.frame_id = "map"
        pose = msg.pose.pose
        pose.position.x, pose.position.y = m.x, m.y
        pose.orientation.z, pose.orientation.w = math.sin(m.yaw / 2), math.cos(m.yaw / 2)
        cov = msg.pose.covariance
        cov[0] = cov[7] = 0.03 ** 2
        cov[35] = math.radians(1.5) ** 2
        self.pose_pub.publish(msg)
        self.last = self.now()
        txt = f"ArUco {m.marker}: corregido {shift * 100:.1f} cm, {math.degrees(turn):+.1f}°."
        self.get_logger().info(txt)
        return True, txt

    def confirmed(self, m):
        # Una corrección grande solo se acepta si el marcador se ve igual durante 1 s
        since = m.stamp - Duration(seconds=CONFIRM_TIME + 0.5)
        same = [r for r in self.hist if r.marker == m.marker and r.stamp >= since]
        return (len(same) >= 5
                and (same[-1].stamp - same[0].stamp).nanoseconds / 1e9 >= CONFIRM_TIME
                and all(math.hypot(r.x - m.x, r.y - m.y) < 0.05
                        and abs(normalize_angle(r.yaw - m.yaw)) < math.radians(2) for r in same))

    def on_correct(self, req, res):
        since = self.get_clock().now() - Duration(seconds=1.0)
        recent = [r for r in self.hist if r.stamp >= since]
        if len(recent) < 3:
            res.success, res.message = False, "No se ha visto ningún ArUco con claridad en el último segundo."
            return res
        n = len(recent)
        avg = Meas(recent[-1].stamp, recent[-1].marker,
                   sum(r.x for r in recent) / n,
                   sum(r.y for r in recent) / n,
                   math.atan2(sum(math.sin(r.yaw) for r in recent), sum(math.cos(r.yaw) for r in recent)))
        if (diff := self.diff(avg)) is None:
            res.success, res.message = False, "No hay una estimación de pose actual con la que comparar."
        else:
            res.success, res.message = self.correct(avg, *diff)
        return res


def main():
    rclpy.init()
    node = ArucoLocalizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
