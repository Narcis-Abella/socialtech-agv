#!/usr/bin/env python3
"""The tablet's live view while a recording is under way (ops/record_bag.sh with VISTA=1 starts it, next to FAST-LIO2, below the recorder's priority).

Each FAST-LIO2 scan (/cloud_registered, already placed in the world) becomes one line on the TCP port that tablet_bridge uses while navigating (127.0.0.1:8765,
one JSON object per line; ops/tablet/tablet_host.py connects to it): {"tipo": "vista", "t": the scan's stamp, "pose": {"x", "y", "yaw"} or null,
"pared": [[x_cm, y_cm], ...], "suelo": [[x_cm, y_cm], ...]} (vista_core.celdas). Nothing goes out until imu_s seconds of /livox/imu, from the first one, have
given the level (the chair is still then: the recording starts with the still phase). Best effort on every topic: a slow tablet never holds FAST-LIO2 back."""
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2
from sensor_msgs_py import point_cloud2

import vista_core
from tablet_bridge import Puerto


class VistaMapeo(Node):
    def __init__(self):
        super().__init__("vista_mapeo")
        P = self.declare_parameter
        self.altura = P("altura_sensor", 0.53).value
        self.imu_s = P("imu_s", 2.0).value
        self.puerto = Puerto(P("puerto", 8765).value, self.get_logger())
        self.R, self.acc, self.t_imu0, self.odom = None, [], None, None
        self.sub_imu = self.create_subscription(Imu, "/livox/imu", self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/Odometry", lambda m: setattr(self, "odom", m.pose.pose), qos_profile_sensor_data)
        self.create_subscription(PointCloud2, "/cloud_registered", self.on_scan, qos_profile_sensor_data)

    def on_imu(self, m):
        if self.R is not None:
            return
        now = time.monotonic()
        self.t_imu0 = self.t_imu0 or now
        a = m.linear_acceleration
        self.acc.append((a.x, a.y, a.z))
        if now - self.t_imu0 >= self.imu_s:
            self.R = vista_core.nivel(np.mean(self.acc, axis=0))
            self.get_logger().info(f"levelled from {len(self.acc)} IMU messages")

    def on_scan(self, m):
        while not self.puerto.q.empty():          # the tablet server's heartbeats: nothing to do with them here
            self.puerto.q.get_nowait()
        if self.R is None:
            return
        if self.sub_imu is not None:              # not from inside its own callback
            self.destroy_subscription(self.sub_imu)
            self.sub_imu = None
        xyz = point_cloud2.read_points_numpy(m, field_names=("x", "y", "z"), skip_nans=True)
        pared, suelo = vista_core.celdas(xyz, self.R, self.altura)
        pose = None
        if self.odom is not None:
            p, q = self.odom.position, self.odom.orientation
            pose = vista_core.pose_plana((p.x, p.y, p.z), (q.x, q.y, q.z, q.w), self.R)
        self.puerto.enviar({"tipo": "vista", "t": m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, "pose": pose, "pared": pared, "suelo": suelo})


def main():
    rclpy.init()
    node = VistaMapeo()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
