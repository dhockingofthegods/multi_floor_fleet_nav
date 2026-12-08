#!/usr/bin/env python3
"""Capture live camera reference images from inside Lift1 across L1/L2/L3 in a single Gazebo session."""

import argparse
import math
import os
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rmf_lift_msgs.msg import LiftRequest, LiftState
from sensor_msgs.msg import Image


def _yaw_from_quat(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def _norm_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class ReferenceCaptureNode(Node):
    def __init__(self, robot_ns: str = "amr_1", lift_name: str = "Lift1") -> None:
        super().__init__(
            "capture_floor_references",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self.ns = robot_ns.strip("/")
        self.lift_name = lift_name

        self.lift_state: LiftState | None = None
        self.odom_pose: tuple[float, float, float] | None = None
        self.latest_img: Image | None = None

        self.cmd_pub = self.create_publisher(Twist, f"/{self.ns}/cmd_vel", 10)
        self.req_pub = self.create_publisher(LiftRequest, "/lift_requests", 10)

        self.create_subscription(
            LiftState,
            "/lift_states",
            lambda m: setattr(self, "lift_state", m) if m.lift_name == self.lift_name else None,
            10,
        )
        self.create_subscription(Odometry, f"/{self.ns}/odom", self._on_odom, 10)
        self.create_subscription(
            Image, f"/{self.ns}/camera/image", lambda m: setattr(self, "latest_img", m), qos_profile_sensor_data
        )

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        self.odom_pose = (float(p.x), float(p.y), _yaw_from_quat(msg.pose.pose.orientation))

    def stop_robot(self) -> None:
        self.cmd_pub.publish(Twist())

    def wait_streams(self, timeout_s: float = 45.0) -> None:
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            if (
                self.lift_state is not None
                and self.req_pub.get_subscription_count() > 0
                and self.odom_pose is not None
                and self.latest_img is not None
                and self.get_clock().now().nanoseconds > 0
            ):
                print(
                    f"Streams ready (subs={self.req_pub.get_subscription_count()}, "
                    f"lift=({self.lift_state.current_floor},{self.lift_state.door_state},{self.lift_state.session_id!r}))",
                    flush=True,
                )
                return
            time.sleep(0.1)
        raise RuntimeError("Timed out waiting for /lift_states, /amr_1/odom, /amr_1/camera/image, and /clock")

    def call_lift_and_wait(self, floor: str, stable_s: float = 1.5, timeout_s: float = 50.0) -> None:
        t0 = time.time()
        last_pub = 0.0
        stable_since = None
        last_seen = None
        while time.time() - t0 < timeout_s:
            now_wall = time.time()
            if now_wall - last_pub >= 0.5:
                req = LiftRequest()
                req.lift_name = self.lift_name
                req.request_time = self.get_clock().now().to_msg()
                req.session_id = "amr_1"
                req.request_type = LiftRequest.REQUEST_AGV_MODE
                req.destination_floor = floor
                req.door_state = LiftRequest.DOOR_OPEN
                self.req_pub.publish(req)
                last_pub = now_wall

            st = self.lift_state
            if st is not None:
                cur = (st.current_floor, st.destination_floor, st.door_state, st.motion_state, st.session_id)
                if cur != last_seen:
                    print(f"  [Lift1 -> {floor} t+{now_wall - t0:.1f}s] {cur}", flush=True)
                    last_seen = cur
            if (
                st is not None
                and st.current_floor == floor
                and st.door_state == LiftState.DOOR_OPEN
                and st.motion_state == LiftState.MOTION_STOPPED
            ):
                if stable_since is None:
                    stable_since = now_wall
                elif now_wall - stable_since >= stable_s:
                    return
            else:
                stable_since = None
            time.sleep(0.1)
        raise RuntimeError(f"Timed out waiting for {self.lift_name} at {floor} with door open (last={last_seen})")

    def drive_straight(self, dist_m: float, speed: float = 0.45, timeout_s: float = 20.0) -> None:
        assert self.odom_pose is not None
        x0, y0, _ = self.odom_pose
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            x, y, _ = self.odom_pose
            rem = dist_m - math.hypot(x - x0, y - y0)
            if rem <= 0.04:
                self.stop_robot()
                return
            tw = Twist()
            tw.linear.x = max(0.14, min(speed, 0.9 * rem))
            self.cmd_pub.publish(tw)
            time.sleep(0.05)
        self.stop_robot()
        raise RuntimeError(f"drive_straight({dist_m}m) timed out")

    def rotate_delta(self, delta_yaw: float, timeout_s: float = 18.0) -> None:
        assert self.odom_pose is not None
        prev_yaw = self.odom_pose[2]
        accum = 0.0
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            cur_yaw = self.odom_pose[2]
            accum += _norm_angle(cur_yaw - prev_yaw)
            prev_yaw = cur_yaw
            rem = delta_yaw - accum
            if abs(rem) <= 0.05:
                self.stop_robot()
                return
            tw = Twist()
            wz = max(-0.85, min(0.85, 1.4 * rem))
            if abs(wz) < 0.25:
                wz = math.copysign(0.25, rem)
            tw.angular.z = wz
            self.cmd_pub.publish(tw)
            time.sleep(0.05)
        self.stop_robot()
        raise RuntimeError(f"rotate_delta({delta_yaw:.2f}) timed out")

    def end_session(self, floor: str) -> None:
        req = LiftRequest()
        req.lift_name = self.lift_name
        req.request_time = self.get_clock().now().to_msg()
        req.session_id = "amr_1"
        req.request_type = LiftRequest.REQUEST_END_SESSION
        req.destination_floor = floor
        req.door_state = LiftRequest.DOOR_CLOSED
        for _ in range(3):
            self.req_pub.publish(req)
            time.sleep(0.1)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out-dir", default="/ws/src/amr_relocalization/reference_db")
    parser.add_argument("--floors", nargs="+", default=["L1", "L2", "L3"])
    parser.add_argument("--lift-name", default="Lift1")
    args = parser.parse_args()

    rclpy.init()
    node = ReferenceCaptureNode(lift_name=args.lift_name)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def _spin() -> None:
        try:
            executor.spin()
        except Exception:
            pass

    spin_thread = threading.Thread(target=_spin, daemon=True)
    spin_thread.start()

    try:
        print("1. Waiting for simulation topics (/lift_states, /amr_1/odom, /amr_1/camera/image)...", flush=True)
        node.wait_streams()
        print("2. Calling Lift1 to L1 with door open...", flush=True)
        node.call_lift_and_wait("L1", stable_s=1.5)
        print("3. Driving 2.87m North into Lift1 cabin...", flush=True)
        node.drive_straight(2.87, speed=0.45)
        print("4. Rotating +180 deg in cabin to face doorway...", flush=True)
        node.rotate_delta(math.pi)

        os.makedirs(args.out_dir, exist_ok=True)
        for floor in args.floors:
            print(f"5. Calling Lift1 -> {floor} and waiting for open door...", flush=True)
            node.call_lift_and_wait(floor, stable_s=2.0, timeout_s=55.0)
            time.sleep(0.5)
            msg = node.latest_img
            assert msg is not None
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
            bgr = arr[:, :, ::-1].copy() if msg.encoding.lower() == "rgb8" else arr.copy()
            out_path = os.path.join(args.out_dir, f"{floor}.png")
            cv2.imwrite(out_path, bgr)
            print(f"CAPTURED {floor} reference -> {out_path} ({msg.width}x{msg.height})", flush=True)

        node.end_session(args.floors[-1])
        return 0
    finally:
        try:
            node.stop_robot()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=2.0)
        try:
            node.destroy_node()
        except Exception:
            pass


if __name__ == "__main__":
    sys.exit(main())
