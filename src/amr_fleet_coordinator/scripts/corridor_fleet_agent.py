#!/usr/bin/env python3
"""Onboard VDA 5050 corridor navigation agent (uses onboard /{ns}/odom only, never ground_truth)."""

import argparse
import math
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from amr_msgs.msg import FleetDirective
from amr_msgs.srv import RequestPassage


def _yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _norm_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


BAYS = {
    "BAY_A": (-14.0, 1.30),
    "BAY_B": (-24.0, -1.30),
}

ZONES = [
    ("ZONE_WEST", -30.0, -25.5),
    ("ZONE_MID", -22.5, -15.5),
    ("ZONE_EAST", -12.5, -6.0),
]


class CorridorFleetAgent(Node):
    def __init__(self, robot_ns: str, init_x: float, init_y: float, init_yaw: float, priority: int) -> None:
        super().__init__(
            f"{robot_ns}_fleet_agent",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self.ns = robot_ns.strip("/")
        self.init_x = init_x
        self.init_y = init_y
        self.init_yaw = init_yaw
        self.priority = priority

        self.odom0: tuple[float, float, float] | None = None
        self.map_pose: tuple[float, float, float] | None = None
        self.latest_directive: FleetDirective | None = None
        self.yield_requested_bay: str = ""
        self.hold_released: bool = False

        self.cmd_pub = self.create_publisher(Twist, f"/{self.ns}/cmd_vel", 10)
        self.pose_pub = self.create_publisher(PoseStamped, f"/{self.ns}/fleet_pose", 10)
        self.passage_cli = self.create_client(RequestPassage, "/fleet/request_passage")

        self.create_subscription(Odometry, f"/{self.ns}/odom", self._on_odom, 10)
        self.create_subscription(FleetDirective, f"/{self.ns}/fleet_directive", self._on_directive, 10)
        self.create_timer(0.1, self._publish_fleet_pose)

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        yaw = _yaw_from_quat(msg.pose.pose.orientation)
        if self.odom0 is None:
            self.odom0 = (float(p.x), float(p.y), yaw)
        dx = float(p.x) - self.odom0[0]
        dy = float(p.y) - self.odom0[1]
        cy, sy = math.cos(self.init_yaw), math.sin(self.init_yaw)
        mx = self.init_x + cy * dx - sy * dy
        my = self.init_y + sy * dx + cy * dy
        myaw = _norm_angle(self.init_yaw + _norm_angle(yaw - self.odom0[2]))
        self.map_pose = (mx, my, myaw)

    def _on_directive(self, msg: FleetDirective) -> None:
        self.latest_directive = msg
        if msg.directive == "YIELD_TO_BAY" and msg.target_node_id:
            self.yield_requested_bay = msg.target_node_id
            self.hold_released = False
        elif msg.directive == "RELEASE_HOLD":
            self.hold_released = True

    def _publish_fleet_pose(self) -> None:
        if self.map_pose is None:
            return
        ps = PoseStamped()
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.header.frame_id = "map"
        ps.pose.position.x = self.map_pose[0]
        ps.pose.position.y = self.map_pose[1]
        ps.pose.orientation.z = math.sin(0.5 * self.map_pose[2])
        ps.pose.orientation.w = math.cos(0.5 * self.map_pose[2])
        self.pose_pub.publish(ps)

    def stop(self) -> None:
        self.cmd_pub.publish(Twist())

    def wait_ready(self, timeout_s: float = 40.0) -> None:
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            if (
                self.map_pose is not None
                and self.passage_cli.service_is_ready()
                and self.get_clock().now().nanoseconds > 0
            ):
                return
            time.sleep(0.1)
        raise RuntimeError(f"{self.ns}: agent dependencies not ready")

    def request_passage(self, goal_x: float) -> RequestPassage.Response:
        assert self.map_pose is not None
        cur_x = self.map_pose[0]
        going_east = goal_x > cur_x
        zones_ahead = []
        ordered = ZONES if going_east else list(reversed(ZONES))
        for zid, x_min, x_max in ordered:
            if going_east and x_max >= cur_x - 0.5 and x_min <= goal_x + 0.5:
                zones_ahead.append(zid)
            elif (not going_east) and x_min <= cur_x + 0.5 and x_max >= goal_x - 0.5:
                zones_ahead.append(zid)

        req = RequestPassage.Request()
        req.robot_id = self.ns
        req.priority = int(self.priority)
        req.mutex_zone_ids = zones_ahead
        req.eta_enter_sec = [float(i * 5.0) for i in range(len(zones_ahead))]
        req.eta_exit_sec = [float((i + 1) * 5.0) for i in range(len(zones_ahead))]
        fut = self.passage_cli.call_async(req)
        t0 = time.time()
        while not fut.done() and time.time() - t0 < 5.0:
            time.sleep(0.05)
        if not fut.done():
            raise RuntimeError(f"{self.ns}: request_passage timed out")
        return fut.result()

    def drive_to_point(
        self,
        tx: float,
        ty: float,
        tol: float = 0.14,
        v_max: float = 0.52,
        check_yield: bool = False,
        allow_reverse: bool = False,
        timeout_s: float = 60.0,
    ) -> str:
        """Returns 'REACHED', 'YIELD', or 'TIMEOUT'."""
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            if check_yield and self.yield_requested_bay:
                self.stop()
                return "YIELD"
            assert self.map_pose is not None
            x, y, yaw = self.map_pose
            dx = tx - x
            dy = ty - y
            dist = math.hypot(dx, dy)
            if dist <= tol:
                self.stop()
                return "REACHED"

            target_yaw = math.atan2(dy, dx)
            err = _norm_angle(target_yaw - yaw)
            rev_err = _norm_angle(target_yaw + math.pi - yaw)

            tw = Twist()
            if allow_reverse and abs(rev_err) < abs(err) and abs(rev_err) < 0.7:
                tw.linear.x = -max(0.14, min(v_max * 0.75, 0.8 * dist))
                tw.angular.z = max(-0.9, min(0.9, 1.8 * rev_err))
            elif abs(err) > 0.35:
                tw.angular.z = max(-0.85, min(0.85, 1.6 * err))
                if abs(tw.angular.z) < 0.25:
                    tw.angular.z = math.copysign(0.25, err)
            else:
                tw.linear.x = max(0.15, min(v_max, 0.9 * dist))
                tw.angular.z = max(-0.85, min(0.85, 1.8 * err))
            self.cmd_pub.publish(tw)
            time.sleep(0.05)
        self.stop()
        return "TIMEOUT"

    def run_mission(self, goal_x: float, goal_y: float) -> bool:
        self.wait_ready()
        print(f"[{self.ns}] Agent ready at {self.map_pose}, priority={self.priority}", flush=True)

        # Let both robots publish initial fleet_pose
        time.sleep(0.6)

        t_mission = time.time()
        while time.time() - t_mission < 110.0:
            assert self.map_pose is not None
            if math.hypot(goal_x - self.map_pose[0], goal_y - self.map_pose[1]) <= 0.20:
                self.stop()
                print(f"[{self.ns}] Reached goal ({goal_x:.2f}, {goal_y:.2f})!", flush=True)
                return True

            if self.yield_requested_bay:
                bay_id = self.yield_requested_bay
                bx, by = BAYS[bay_id]
                print(f"[{self.ns}] Yielding to {bay_id} ({bx:.2f}, {by:.2f})...", flush=True)
                # 1. Move to corridor junction aligned with bay entrance (bx, 0.0)
                if abs(self.map_pose[0] - bx) > 0.20:
                    res = self.drive_to_point(bx, 0.0, tol=0.14, v_max=0.50, check_yield=False)
                    if res != "REACHED":
                        return False
                # 2. Pull cleanly into passing bay (bx, by)
                res = self.drive_to_point(bx, by, tol=0.14, v_max=0.40, check_yield=False)
                if res != "REACHED":
                    return False
                print(f"[{self.ns}] Parked inside {bay_id} at {self.map_pose}; waiting RELEASE_HOLD...", flush=True)

                # 3. Wait inside bay for RELEASE_HOLD from C++ FleetCoordinator
                while not self.hold_released and (time.time() - t_mission < 110.0):
                    self.stop()
                    time.sleep(0.1)
                if not self.hold_released:
                    return False

                print(f"[{self.ns}] Received RELEASE_HOLD! Re-entering corridor via ({bx:.2f}, 0.0)...", flush=True)
                self.yield_requested_bay = ""
                res = self.drive_to_point(bx, 0.0, tol=0.14, v_max=0.40, allow_reverse=True)
                if res != "REACHED":
                    return False
                continue

            resp = self.request_passage(goal_x)
            if resp.directive == "YIELD_TO_BAY" and resp.assigned_bay_node_id:
                self.yield_requested_bay = resp.assigned_bay_node_id
                self.hold_released = False
                continue
            if not resp.granted:
                self.stop()
                time.sleep(0.25)
                continue

            # Proceed step-by-step along corridor while monitoring directives at 20 Hz
            status = self.drive_to_point(
                goal_x, goal_y, tol=0.16, v_max=0.55, check_yield=True, timeout_s=75.0
            )
            if status == "REACHED":
                print(f"[{self.ns}] Reached goal ({goal_x:.2f}, {goal_y:.2f}) cleanly!", flush=True)
                return True
            if status == "YIELD":
                continue
            return False
        return False


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot-ns", required=True)
    parser.add_argument("--init-x", type=float, required=True)
    parser.add_argument("--init-y", type=float, required=True)
    parser.add_argument("--init-yaw", type=float, required=True)
    parser.add_argument("--priority", type=int, default=1)
    parser.add_argument("--goal-x", type=float, required=True)
    parser.add_argument("--goal-y", type=float, default=0.0)
    args = parser.parse_args()

    rclpy.init()
    node = CorridorFleetAgent(
        args.robot_ns, args.init_x, args.init_y, args.init_yaw, args.priority
    )
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def _spin() -> None:
        try:
            executor.spin()
        except Exception:
            pass

    th = threading.Thread(target=_spin, daemon=True)
    th.start()

    ok = False
    try:
        ok = node.run_mission(args.goal_x, args.goal_y)
    finally:
        try:
            node.stop()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()
        th.join(timeout=2.0)
        try:
            node.destroy_node()
        except Exception:
            pass
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
