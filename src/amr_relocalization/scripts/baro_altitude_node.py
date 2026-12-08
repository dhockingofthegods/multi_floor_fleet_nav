#!/usr/bin/env python3
"""Gate 1: Barometer + IMU Z-axis filtered floor altitude estimator."""

import math
import statistics

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import FluidPressure, Imu
from std_msgs.msg import Float32


class BaroAltitudeNode(Node):
    def __init__(self) -> None:
        super().__init__("baro_altitude_node")
        self.ns = self.declare_parameter("robot_ns", "amr_1").value.strip("/")
        self.start_floor_z = float(self.declare_parameter("start_floor_z", 0.0).value)
        self.ema_alpha = float(self.declare_parameter("ema_alpha", 0.18).value)
        self.calibration_samples = int(self.declare_parameter("calibration_samples", 15).value)

        self.cal_pressures: list[float] = []
        self.p_ref: float | None = None
        self.z_ema: float | None = None
        self.latest_az: float = 9.81

        self.alt_pub = self.create_publisher(
            Float32, f"/{self.ns}/relocalization/altitude_m", 10
        )
        self.create_subscription(
            FluidPressure, f"/{self.ns}/barometer/pressure", self._on_baro, qos_profile_sensor_data
        )
        self.create_subscription(
            Imu, f"/{self.ns}/imu/data", self._on_imu, qos_profile_sensor_data
        )
        self.create_timer(0.1, self._on_timer)

        self.get_logger().info(
            f"BaroAltitudeNode ready for '{self.ns}' (calibrating {self.calibration_samples} samples)"
        )

    def _on_imu(self, msg: Imu) -> None:
        self.latest_az = float(msg.linear_acceleration.z)

    def _on_baro(self, msg: FluidPressure) -> None:
        p = float(msg.fluid_pressure)
        if not math.isfinite(p) or p < 50000.0 or p > 120000.0:
            return
        if self.p_ref is None:
            self.cal_pressures.append(p)
            if len(self.cal_pressures) >= self.calibration_samples:
                self.p_ref = statistics.median(self.cal_pressures)
                self.z_ema = self.start_floor_z
                self.get_logger().info(
                    f"Barometer calibrated at z={self.start_floor_z:.2f}m: P_ref={self.p_ref:.2f} Pa"
                )
            return

        # Standard hypsometric delta relative to p_ref
        ratio = max(0.5, min(1.5, p / self.p_ref))
        z_raw = self.start_floor_z + 44330.0 * (1.0 - (ratio ** (1.0 / 5.255)))
        # Tighten smoothing when elevator is accelerating vertically (|az - g| > 0.25)
        alpha = self.ema_alpha if abs(self.latest_az - 9.81) < 0.25 else min(0.35, self.ema_alpha * 1.8)
        if self.z_ema is None:
            self.z_ema = z_raw
        else:
            self.z_ema = alpha * z_raw + (1.0 - alpha) * self.z_ema

    def _on_timer(self) -> None:
        if self.z_ema is None:
            return
        out = Float32()
        out.data = float(self.z_ema)
        self.alt_pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BaroAltitudeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
