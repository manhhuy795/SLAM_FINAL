#!/usr/bin/env python3
"""Slip-aware odometry adapter: /odom + /imu/data -> /odom_slip_aware (+ /localization/slip_status).

Rotational slip residual e_w = |odom.wz - imu.gz| (low-pass filtered). When e_w exceeds
slip_threshold, twist.covariance[0] (vx) and [35] (vyaw) are inflated so robot_localization's EKF
trusts the MPU6050 gyro over wheel encoders during slip. If the IMU goes stale, the adapter falls
back to the baseline encoder covariance (no inflation) and reports imu_stale=true.

Pure math lives in SlipEstimator (no ROS imports) so it is unit-testable on Windows.
"""
from __future__ import annotations

import json
import math


class SlipEstimator:
    def __init__(self, slip_threshold=0.18, alpha=0.3, gain=20.0, max_scale=100.0,
                 imu_timeout=0.3, base_vx_var=0.005, base_wz_var=0.05, enable_inflation=True):
        self.slip_threshold = slip_threshold
        self.alpha = alpha
        self.gain = gain
        self.max_scale = max_scale
        self.imu_timeout = imu_timeout
        self.base_vx_var = base_vx_var
        self.base_wz_var = base_wz_var
        self.enable_inflation = enable_inflation
        self.imu_wz = None
        self.imu_stamp = None
        self.e_w = 0.0

    def on_imu(self, wz: float, now: float):
        if math.isfinite(wz):
            self.imu_wz, self.imu_stamp = float(wz), now

    def update(self, odom_wz: float, now: float, vx_var: float = 0.0, wz_var: float = 0.0):
        """Return (vx_var, wz_var, status) for one /odom sample."""
        vx_var = max(vx_var, self.base_vx_var)
        wz_var = max(wz_var, self.base_wz_var)
        stale = self.imu_stamp is None or now - self.imu_stamp > self.imu_timeout
        if stale:
            # Decay the filter so a stale spike cannot latch slip after IMU recovers.
            self.e_w *= 1.0 - self.alpha
            return vx_var, wz_var, {"slip_active": False, "e_w": None, "cov_scale": 1.0,
                                    "slip_ratio": None, "imu_stale": True}
        raw = abs(odom_wz - self.imu_wz)
        self.e_w = self.alpha * raw + (1.0 - self.alpha) * self.e_w
        slip = self.e_w > self.slip_threshold
        scale = 1.0
        if slip and self.enable_inflation:
            scale = min(self.max_scale, 1.0 + self.gain * (self.e_w - self.slip_threshold) / self.slip_threshold)
        ratio = self.e_w / max(abs(odom_wz), abs(self.imu_wz), 0.1)
        return vx_var * scale, wz_var * scale, {
            "slip_active": slip, "e_w": round(self.e_w, 4), "cov_scale": round(scale, 2),
            "slip_ratio": round(ratio, 3), "imu_stale": False,
        }


def main():
    import time

    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    from std_msgs.msg import String

    class SlipAwareOdom(Node):
        def __init__(self):
            super().__init__("slip_aware_odom")
            p = lambda n, d: self.declare_parameter(n, d).value  # noqa: E731
            self.est = SlipEstimator(
                slip_threshold=float(p("slip_threshold", 0.18)),
                alpha=float(p("alpha", 0.3)),
                gain=float(p("cov_gain", 20.0)),
                max_scale=float(p("max_cov_scale", 100.0)),
                imu_timeout=float(p("imu_timeout", 0.3)),
                enable_inflation=bool(p("enable_inflation", True)),
            )
            self.pub = self.create_publisher(Odometry, "/odom_slip_aware", 10)
            self.status_pub = self.create_publisher(String, "/localization/slip_status", 10)
            self.create_subscription(Imu, "/imu/data", self._on_imu, qos_profile_sensor_data)
            self.create_subscription(Odometry, "/odom", self._on_odom, 10)
            self._last_status = 0.0

        def _on_imu(self, msg):
            self.est.on_imu(float(msg.angular_velocity.z), time.monotonic())

        def _on_odom(self, msg):
            now = time.monotonic()
            cov = list(msg.twist.covariance)
            cov[0], cov[35], status = self.est.update(
                float(msg.twist.twist.angular.z), now, cov[0], cov[35])
            msg.twist.covariance = cov
            self.pub.publish(msg)
            if now - self._last_status >= 0.1:  # 10 Hz telemetry is enough for the 5 Hz recorder
                self._last_status = now
                self.status_pub.publish(String(data=json.dumps(status)))

    rclpy.init()
    node = SlipAwareOdom()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
