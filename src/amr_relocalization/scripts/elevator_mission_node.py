#!/usr/bin/env python3
"""Stage 2 Multi-Floor Elevator Mission Orchestrator with 3-Gate Verification & Dynamic Map Switching."""

import argparse
import json
import math
import os
import sys
import threading
import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap, LoadMap
from nav_msgs.msg import Odometry
from rmf_lift_msgs.msg import LiftRequest, LiftState
from std_msgs.msg import Float32
from amr_msgs.srv import VerifyFloor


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


def _wait_future(fut, timeout_s: float = 10.0) -> bool:
    t0 = time.time()
    while not fut.done():
        if time.time() - t0 >= timeout_s:
            return False
        time.sleep(0.05)
    return True


class LiftStartupRaceError(RuntimeError):
    """Raised when LiftPlugin cold-start drops /lift_requests so caller can fail fast & retry."""


class ElevatorMissionNode(Node):
    def __init__(self, robot_ns: str = "amr_1", lift_name: str = "Lift1") -> None:
        super().__init__(
            "elevator_mission_node",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self.ns = robot_ns.strip("/")
        self.lift_name = lift_name

        self.lift_state: LiftState | None = None
        self.odom_pose: tuple[float, float, float] | None = None
        self.gt_pose: tuple[float, float, float, float] | None = None
        self.baro_alt_m: float | None = None

        self.cmd_pub = self.create_publisher(Twist, f"/{self.ns}/cmd_vel_teleop", 10)
        self.lift_req_pub = self.create_publisher(LiftRequest, "/lift_requests", 10)
        self.init_pose_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)

        self.create_subscription(
            LiftState,
            "/lift_states",
            lambda m: setattr(self, "lift_state", m) if m.lift_name == self.lift_name else None,
            10,
        )
        self.create_subscription(
            Odometry,
            f"/{self.ns}/odometry/filtered",
            self._on_odom,
            10,
        )
        self.create_subscription(
            Odometry,
            f"/{self.ns}/ground_truth/odom",
            self._on_gt,
            10,
        )
        self.create_subscription(
            Float32,
            f"/{self.ns}/relocalization/altitude_m",
            lambda m: setattr(self, "baro_alt_m", float(m.data)),
            10,
        )

        self.verify_cli = self.create_client(VerifyFloor, f"/{self.ns}/verify_floor")
        self.load_map_cli = self.create_client(LoadMap, "/map_server/load_map")
        self.clear_local_cli = self.create_client(
            ClearEntireCostmap, "/local_costmap/clear_entirely_local_costmap"
        )
        self.clear_global_cli = self.create_client(
            ClearEntireCostmap, "/global_costmap/clear_entirely_global_costmap"
        )
        self.bt_state_cli = self.create_client(GetState, "/bt_navigator/get_state")
        self.nav_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        self.odom_pose = (float(p.x), float(p.y), _yaw_from_quat(msg.pose.pose.orientation))

    def _on_gt(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        self.gt_pose = (float(p.x), float(p.y), float(p.z), _yaw_from_quat(msg.pose.pose.orientation))

    def _stop_robot(self) -> None:
        self.cmd_pub.publish(Twist())

    def wait_ready(self, timeout_s: float = 75.0) -> None:
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            bt_ok = False
            if self.bt_state_cli.service_is_ready():
                f = self.bt_state_cli.call_async(GetState.Request())
                if _wait_future(f, timeout_s=1.0):
                    bt_ok = f.result().current_state.id == 3
            if (
                bt_ok
                and self.lift_state is not None
                and self.lift_req_pub.get_subscription_count() > 0
                and self.get_clock().now().nanoseconds > 0
                and self.odom_pose is not None
                and self.baro_alt_m is not None
                and self.verify_cli.service_is_ready()
                and self.load_map_cli.service_is_ready()
                and self.nav_client.server_is_ready()
            ):
                print(
                    f"Dependencies ready at t+{time.time() - t0:.1f}s "
                    f"(alt={self.baro_alt_m:.2f}m, lift_subs={self.lift_req_pub.get_subscription_count()})",
                    flush=True,
                )
                return
            time.sleep(0.2)
        raise RuntimeError("ElevatorMissionNode dependencies not ready within timeout")

    def call_lift_and_wait(
        self,
        floor: str,
        door_open: bool = True,
        timeout_s: float = 70.0,
        fail_fast_no_session_s: float = 0.0,
    ) -> None:
        t0 = time.time()
        last_pub = 0.0
        last_hb = 0.0
        stable_since = None
        last_seen = None
        target_door = LiftRequest.DOOR_OPEN if door_open else LiftRequest.DOOR_CLOSED
        while time.time() - t0 < timeout_s:
            now_wall = time.time()
            if now_wall - last_pub >= 0.5:
                req = LiftRequest()
                req.lift_name = self.lift_name
                req.request_time = self.get_clock().now().to_msg()
                req.session_id = "amr_1"
                req.request_type = LiftRequest.REQUEST_AGV_MODE
                req.destination_floor = floor
                req.door_state = target_door
                self.lift_req_pub.publish(req)
                last_pub = now_wall

            st = self.lift_state
            if st is not None:
                cur = (st.current_floor, st.destination_floor, st.door_state, st.motion_state, st.session_id)
                if cur != last_seen or (now_wall - last_hb >= 5.0):
                    sim_s = self.get_clock().now().nanoseconds / 1e9
                    print(
                        f"  [Lift1 -> {floor} t+{now_wall - t0:.1f}s sim={sim_s:.1f}s subs={self.lift_req_pub.get_subscription_count()}] {cur}",
                        flush=True,
                    )
                    last_seen = cur
                    last_hb = now_wall
                if (
                    fail_fast_no_session_s > 0.0
                    and (now_wall - t0) >= fail_fast_no_session_s
                    and st.session_id == ""
                ):
                    raise LiftStartupRaceError(
                        f"LiftPlugin cold-start race detected: {self.lift_name} still idle with empty session_id after {fail_fast_no_session_s:.1f}s"
                    )
            if (
                st is not None
                and st.current_floor == floor
                and st.motion_state == LiftState.MOTION_STOPPED
                and st.door_state == target_door
            ):
                if stable_since is None:
                    stable_since = now_wall
                elif now_wall - stable_since >= 1.8:
                    return
            else:
                stable_since = None
            time.sleep(0.1)
        raise RuntimeError(f"Timed out waiting for {self.lift_name} at {floor} (door={target_door}, last={last_seen})")

    def release_lift(self, floor: str) -> None:
        req = LiftRequest()
        req.lift_name = self.lift_name
        req.request_time = self.get_clock().now().to_msg()
        req.session_id = "amr_1"
        req.request_type = LiftRequest.REQUEST_END_SESSION
        req.destination_floor = floor
        req.door_state = LiftRequest.DOOR_CLOSED
        for _ in range(3):
            self.lift_req_pub.publish(req)
            time.sleep(0.1)

    def drive_straight_odom(self, dist_m: float, speed: float = 0.42, timeout_s: float = 20.0) -> None:
        """Drive straight by `dist_m` using onboard EKF odom only."""
        assert self.odom_pose is not None
        x0, y0, _ = self.odom_pose
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            x, y, _ = self.odom_pose
            traveled = math.hypot(x - x0, y - y0)
            rem = dist_m - traveled
            if rem <= 0.04:
                self._stop_robot()
                return
            tw = Twist()
            tw.linear.x = max(0.14, min(speed, 0.9 * rem))
            self.cmd_pub.publish(tw)
            time.sleep(0.05)
        self._stop_robot()
        raise RuntimeError(f"drive_straight_odom({dist_m}m) timed out")

    def rotate_to_odom_delta(self, delta_yaw: float, timeout_s: float = 18.0) -> None:
        """Rotate in place by `delta_yaw` rad using onboard EKF odom only."""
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
                self._stop_robot()
                return
            tw = Twist()
            wz = max(-0.85, min(0.85, 1.4 * rem))
            if abs(wz) < 0.25:
                wz = math.copysign(0.25, rem)
            tw.angular.z = wz
            self.cmd_pub.publish(tw)
            time.sleep(0.05)
        self._stop_robot()
        raise RuntimeError(f"rotate_to_odom_delta({delta_yaw:.2f}) timed out")

    def call_verify_floor(self, expected_floor_id: int, expected_dz: float) -> VerifyFloor.Response:
        req = VerifyFloor.Request()
        req.robot_id = self.ns
        req.expected_floor = int(expected_floor_id)
        req.expected_delta_z = float(expected_dz)
        req.measured_delta_z = float(self.baro_alt_m or 0.0)
        fut = self.verify_cli.call_async(req)
        if not _wait_future(fut, timeout_s=10.0):
            raise RuntimeError("verify_floor service call timed out")
        return fut.result()

    def clear_costmaps(self) -> None:
        for cli in (self.clear_local_cli, self.clear_global_cli):
            if cli.service_is_ready():
                cf = cli.call_async(ClearEntireCostmap.Request())
                _wait_future(cf, timeout_s=3.0)

    def switch_map_and_reset_amcl(self, floor_name: str, x: float, y: float, yaw: float) -> None:
        loc_share = get_package_share_directory("amr_localization")
        map_url = os.path.join(loc_share, "maps", f"rmf_hotel_{floor_name}.yaml")

        req = LoadMap.Request()
        req.map_url = map_url
        fut = self.load_map_cli.call_async(req)
        if not _wait_future(fut, timeout_s=10.0) or fut.result().result != LoadMap.Response.RESULT_SUCCESS:
            raise RuntimeError(f"LoadMap failed for {map_url}")

        self.clear_costmaps()

        ip = PoseWithCovarianceStamped()
        ip.header.stamp = self.get_clock().now().to_msg()
        ip.header.frame_id = "map"
        ip.pose.pose.position.x = x
        ip.pose.pose.position.y = y
        ip.pose.pose.orientation.z = math.sin(0.5 * yaw)
        ip.pose.pose.orientation.w = math.cos(0.5 * yaw)
        ip.pose.covariance[0] = 0.15
        ip.pose.covariance[7] = 0.15
        ip.pose.covariance[35] = 0.08
        for _ in range(5):
            self.init_pose_pub.publish(ip)
            time.sleep(0.1)

        # Let costmaps & AMCL digest new floor map
        time.sleep(2.0)

    def navigate_to_goal(self, gx: float, gy: float, gyaw: float, timeout_s: float = 40.0) -> int:
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = gx
        goal_msg.pose.pose.position.y = gy
        goal_msg.pose.pose.orientation.z = math.sin(0.5 * gyaw)
        goal_msg.pose.pose.orientation.w = math.cos(0.5 * gyaw)

        sf = self.nav_client.send_goal_async(goal_msg)
        if not _wait_future(sf, timeout_s=10.0):
            raise RuntimeError("send_goal_async timed out")
        gh = sf.result()
        if not gh.accepted:
            raise RuntimeError("NavigateToPose rejected on target floor")

        rf = gh.get_result_async()
        if not _wait_future(rf, timeout_s=timeout_s):
            cf = gh.cancel_goal_async()
            _wait_future(cf, timeout_s=2.0)
            return -1
        return int(rf.result().status)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--start-floor", default="L1")
    parser.add_argument("--target-floor", default="L3")
    parser.add_argument("--inject-wrong-floor", default="")
    parser.add_argument("--recover-wrong-floor", action="store_true")
    parser.add_argument("--goal-x", type=float, default=15.50)
    parser.add_argument("--goal-y", type=float, default=-21.80)
    parser.add_argument("--goal-yaw", type=float, default=3.14159)
    parser.add_argument("--out-json", required=True)
    args = parser.parse_args()

    start_id = int(args.start_floor[1:])
    target_id = int(args.target_floor[1:])
    expected_dz = (target_id - start_id) * 8.0

    rclpy.init()
    node = ElevatorMissionNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def _spin() -> None:
        try:
            executor.spin()
        except Exception:
            pass

    spin_thread = threading.Thread(target=_spin, daemon=True)
    spin_thread.start()

    t_mission0 = time.time()
    report = {
        "scenario": "S5B_WRONG_FLOOR_TRAP" if args.inject_wrong_floor else "S5_MULTIFLOOR_L1_TO_L3",
        "start_floor": args.start_floor,
        "target_floor": args.target_floor,
        "injected_floor": args.inject_wrong_floor or args.target_floor,
        "wrong_floor_blocked": False,
        "recovered_to_target": False,
    }

    try:
        node.wait_ready()
        print(f"1. Calling Lift1 to {args.start_floor}...", flush=True)
        node.call_lift_and_wait(args.start_floor, door_open=True, fail_fast_no_session_s=12.0)

        print("2. Entering Lift1 cabin (2.87m North)...", flush=True)
        node.drive_straight_odom(2.87, speed=0.45)

        print("3. Rotating 180 deg in cabin to face doorway...", flush=True)
        node.rotate_to_odom_delta(math.pi)

        first_dest = args.inject_wrong_floor if args.inject_wrong_floor else args.target_floor
        print(f"4. Riding Lift1 to {first_dest} (expected={args.target_floor})...", flush=True)
        node.call_lift_and_wait(first_dest, door_open=True, timeout_s=55.0)
        # Wait 1.5s for barometer EMA and camera stream to settle
        time.sleep(1.5)

        v1 = node.call_verify_floor(target_id, expected_dz)
        report["initial_verify"] = {
            "approved_to_exit": bool(v1.approved_to_exit),
            "gate1_altitude_pass": bool(v1.gate1_altitude_pass),
            "gate2_visual_pass": bool(v1.gate2_visual_pass),
            "gate3_lidar_pass": bool(v1.gate3_lidar_pass),
            "estimated_floor": int(v1.estimated_floor),
            "measured_delta_z_m": round(float(node.baro_alt_m or 0.0), 3),
            "visual_margin_ratio": round(float(v1.visual_margin_ratio), 3),
            "lidar_inlier_ratio": round(float(v1.lidar_inlier_ratio), 3),
        }
        print("5. Initial 3-Gate VerifyFloor:", json.dumps(report["initial_verify"]), flush=True)

        if not v1.approved_to_exit:
            report["wrong_floor_blocked"] = True
            if node.gt_pose is not None:
                # Confirm robot stayed safely inside Lift1 cabin (y > -20.0)
                report["blocked_inside_cabin"] = bool(node.gt_pose[1] > -20.0)
            if args.recover_wrong_floor:
                print(f"6. Wrong floor blocked! Recovering Lift1 -> {args.target_floor}...", flush=True)
                node.call_lift_and_wait(args.target_floor, door_open=True, timeout_s=55.0)
                time.sleep(1.5)
                v2 = node.call_verify_floor(target_id, expected_dz)
                report["recovery_verify"] = {
                    "approved_to_exit": bool(v2.approved_to_exit),
                    "gate1_altitude_pass": bool(v2.gate1_altitude_pass),
                    "gate2_visual_pass": bool(v2.gate2_visual_pass),
                    "gate3_lidar_pass": bool(v2.gate3_lidar_pass),
                    "estimated_floor": int(v2.estimated_floor),
                    "measured_delta_z_m": round(float(node.baro_alt_m or 0.0), 3),
                    "visual_margin_ratio": round(float(v2.visual_margin_ratio), 3),
                    "lidar_inlier_ratio": round(float(v2.lidar_inlier_ratio), 3),
                }
                print("   Recovery 3-Gate VerifyFloor:", json.dumps(report["recovery_verify"]), flush=True)
                approved = bool(v2.approved_to_exit)
                report["recovered_to_target"] = approved
            else:
                approved = False
        else:
            approved = True

        if approved:
            print(f"7. Switching static map -> rmf_hotel_{args.target_floor}.yaml and exiting Lift1...", flush=True)
            node.switch_map_and_reset_amcl(args.target_floor, 19.77, -18.93, -1.5708)
            node.drive_straight_odom(2.55, speed=0.45)
            node.release_lift(args.target_floor)
            print("   Aligning West (-90 deg) down target corridor...", flush=True)
            node.rotate_to_odom_delta(-math.pi / 2.0)
            node.clear_costmaps()
            time.sleep(0.8)

            print(f"8. Navigating on {args.target_floor} to ({args.goal_x:.2f}, {args.goal_y:.2f})...", flush=True)
            nav_status = node.navigate_to_goal(args.goal_x, args.goal_y, args.goal_yaw, timeout_s=40.0)
            gx, gy, gz, _ = node.gt_pose if node.gt_pose else (0.0, 0.0, 0.0, 0.0)
            dist = math.hypot(args.goal_x - gx, args.goal_y - gy)
            report["nav_status"] = nav_status
            report["final_gt_pose"] = [round(gx, 3), round(gy, 3), round(gz, 3)]
            report["final_dist_to_goal_m"] = round(dist, 3)
            report["goal_reached"] = bool(nav_status == 4 or dist <= 0.45)
        else:
            report["goal_reached"] = False

        report["elapsed_s"] = round(time.time() - t_mission0, 2)
        os.makedirs(os.path.dirname(os.path.abspath(args.out_json)), exist_ok=True)
        with open(args.out_json, "w", encoding="utf-8") as f:
            json.dump(report, f, indent=2)
        print("STAGE2_RESULT:", json.dumps(report), flush=True)
    except LiftStartupRaceError as exc:
        print(f"LIFT_STARTUP_RACE (exit 42): {exc}", file=sys.stderr, flush=True)
        return 42
    finally:
        try:
            node._stop_robot()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=2.0)
        try:
            node.destroy_node()
        except Exception:
            pass

    return 0


if __name__ == "__main__":
    sys.exit(main())
