#!/usr/bin/env python3
import math

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Int32

QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)


class ArucoDetector(Node):
    def __init__(self):
        super().__init__("aruco_detector")
        self.size = self.declare_parameter("marker_size", 0.10).value
        self.max_id = self.declare_parameter("max_id", 10).value
        self.K = self.dist = None

        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000), params)
        # Frame del marcador (X a la derecha, Y arriba), mismo orden de esquinas que OpenCV
        h = self.size / 2
        self.obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]])

        self.pose_pub = self.create_publisher(PoseStamped, "aruco/camera_pose", QOS)
        self.id_pub = self.create_publisher(Int32, "aruco/id", QOS)
        self.img_pub = self.create_publisher(Image, "aruco/image", QOS)
        self.create_subscription(CameraInfo, "camera/camera_info", self.on_info, QOS)
        self.create_subscription(Image, "camera/image", self.on_image, QOS)

    def on_info(self, msg):
        self.K = np.array(msg.k).reshape(3, 3)
        self.dist = np.array(msg.d) if len(msg.d) else np.zeros(5)

    def on_image(self, msg):
        if self.K is None:
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        img = img.reshape(msg.height, msg.width, 3)
        gray = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY if msg.encoding == "rgb8" else cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)
        ids = np.empty(0, int) if ids is None else ids

        draw = self.img_pub.get_subscription_count() > 0
        out = img.copy() if draw else None
        seen = []
        for c, idx in zip(corners, ids.ravel().tolist()):
            if not 1 <= idx <= self.max_id:
                continue
            yaw, R, t = self.solve(c.reshape(4, 2))
            self.publish(msg.header.stamp, idx, yaw, R, t)
            if draw:
                cv2.drawFrameAxes(out, self.K, self.dist, cv2.Rodrigues(R)[0], t, self.size / 2)
            seen.append(idx)

        if draw:
            cv2.aruco.drawDetectedMarkers(out, corners, ids if len(ids) else None)
            self.img_pub.publish(Image(header=msg.header, height=msg.height, width=msg.width,
                                       encoding=msg.encoding, step=msg.width * 3, data=out.tobytes()))
        if seen:
            self.get_logger().info(f"ArUco vistos: {seen}", throttle_duration_sec=1.0)

    def solve(self, px):
        # Solo se busca el yaw porque la cámara está horizontal. Ver memoria, apartado 4.1.
        uv = cv2.undistortPoints(px.reshape(4, 1, 2), self.K, self.dist, P=self.K).reshape(4, 2)
        best = min((self.fit(uv, math.radians(d)) for d in range(-70, 71)), key=lambda r: r[0])
        deg = math.degrees(best[1])
        best = min((self.fit(uv, math.radians(deg + d / 20)) for d in range(-20, 21)), key=lambda r: r[0])
        return best[1:]

    def fit(self, uv, yaw):
        # Marcador -> cámara: 180° sobre X y luego yaw sobre Y
        c, s = math.cos(yaw), math.sin(yaw)
        R = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]) @ np.diag([1.0, -1.0, -1.0])
        P = self.obj @ R.T
        fx, fy, cx, cy = self.K[0, 0], self.K[1, 1], self.K[0, 2], self.K[1, 2]
        u, v = uv.T

        # Con el yaw fijado, t se calcula por mínimos cuadrados con las 4 esquinas.
        zero, one = np.zeros(4), np.ones(4)
        A = np.vstack([np.column_stack([fx * one, zero, cx - u]),
                       np.column_stack([zero, fy * one, cy - v])])
        b = np.concatenate([(u - cx) * P[:, 2] - fx * P[:, 0], (v - cy) * P[:, 2] - fy * P[:, 1]])
        t = np.linalg.lstsq(A, b, rcond=None)[0]

        Q = P + t
        err = np.sum((cx + fx * Q[:, 0] / Q[:, 2] - u) ** 2 + (cy + fy * Q[:, 1] / Q[:, 2] - v) ** 2)
        return err, yaw, R, t.reshape(3, 1)

    def publish(self, stamp, idx, yaw, R, t):
        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = f"aruco_{idx}"
        p = msg.pose.position
        p.x, p.y, p.z = map(float, (-R.T @ t).ravel())  # cámara en el frame del marcador (inversa de R, t)
        o = msg.pose.orientation
        o.x, o.y, o.z, o.w = math.cos(yaw / 2), 0.0, -math.sin(yaw / 2), 0.0  # orientación de la cámara respecto al marcador
        self.pose_pub.publish(msg)
        self.id_pub.publish(Int32(data=idx))


def main():
    rclpy.init()
    node = ArucoDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
