#!/usr/bin/env python3
"""Stage 3 Live Test 2 (S7_NARROW_CORRIDOR_FLEET_DEADLOCK): Dual-Robot VDA 5050 Passing Bay Yield KPI."""

import argparse
import json
import math
import os
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from nav_msgs.msg import Odometry
from amr_msgs.msg import FleetDirective


class FleetAuditMonitor(Node):
    def __init__(self) -> None:
        super().__init__(
            "stage3_fleet_audit_monitor",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self.gt: dict[str, tuple[float, float, float]] = {}
        self.amr2_directives: list[dict] = []

        self.create_subscription(
            Odometry, "/amr_1/ground_truth/odom",
            lambda m: self.gt.__setitem__("amr_1", (float(m.pose.pose.position.x), float(m.pose.pose.position.y), float(m.pose.pose.position.z))),
            10,
        )
        self.create_subscription(
            Odometry, "/amr_2/ground_truth/odom",
            lambda m: self.gt.__setitem__("amr_2", (float(m.pose.pose.position.x), float(m.pose.pose.position.y), float(m.pose.pose.position.z))),
            10,
        )
        self.create_subscription(
            FleetDirective, "/amr_2/fleet_directive", self._on_amr2_dir, 10
        )

    def _on_amr2_dir(self, msg: FleetDirective) -> None:
        self.amr2_directives.append({
            "directive": msg.directive,
            "target_node_id": msg.target_node_id,
            "reason": msg.reason,
        })


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out-json", default="/ws/src/amr_benchmarks/results/stage3_s7_fleet_deadlock.json")
    args = parser.parse_args()

    rclpy.init()
    mon = FleetAuditMonitor()
    ex = SingleThreadedExecutor()
    ex.add_node(mon)

    def _spin() -> None:
        try:
            ex.spin()
        except Exception:
            pass

    th = threading.Thread(target=_spin, daemon=True)
    th.start()

    # Wait for both robots in Gazebo before spawning agents
    t0 = time.time()
    while time.time() - t0 < 40.0 and ("amr_1" not in mon.gt or "amr_2" not in mon.gt):
        time.sleep(0.1)
    if "amr_1" not in mon.gt or "amr_2" not in mon.gt:
        raise RuntimeError("Timed out waiting for dual-robot ground_truth/odom topics")

    agent_script = "/ws/install/amr_fleet_coordinator/lib/amr_fleet_coordinator/corridor_fleet_agent.py"
    p1 = subprocess.Popen([
        "python3", "-u", agent_script,
        "--robot-ns", "amr_1", "--init-x", "-27.5", "--init-y", "0.0", "--init-yaw", "0.0",
        "--priority", "10", "--goal-x", "-4.5", "--goal-y", "0.0",
    ])
    p2 = subprocess.Popen([
        "python3", "-u", agent_script,
        "--robot-ns", "amr_2", "--init-x", "-8.5", "--init-y", "0.0", "--init-yaw", "3.14159",
        "--priority", "1", "--goal-x", "-27.5", "--goal-y", "0.0",
    ])

    min_center_dist = 999.0
    max_y_amr2 = 0.0
    t_run0 = time.time()
    try:
        while time.time() - t_run0 < 120.0:
            if "amr_1" in mon.gt and "amr_2" in mon.gt:
                p_a = mon.gt["amr_1"]
                p_b = mon.gt["amr_2"]
                d = math.hypot(p_a[0] - p_b[0], p_a[1] - p_b[1])
                min_center_dist = min(min_center_dist, d)
                max_y_amr2 = max(max_y_amr2, p_b[1])
            if p1.poll() is not None and p2.poll() is not None:
                break
            time.sleep(0.05)

        rc1 = p1.poll() if p1.poll() is not None else -1
        rc2 = p2.poll() if p2.poll() is not None else -1
        for p in (p1, p2):
            if p.poll() is None:
                p.terminate()

        gt1 = mon.gt.get("amr_1", (0.0, 0.0, 0.0))
        gt2 = mon.gt.get("amr_2", (0.0, 0.0, 0.0))
        dist1 = math.hypot(-4.5 - gt1[0], 0.0 - gt1[1])
        dist2 = math.hypot(-27.5 - gt2[0], 0.0 - gt2[1])
        dirs = [d["directive"] for d in mon.amr2_directives]
        yield_bay_seen = any(d == "YIELD_TO_BAY" for d in dirs)
        release_seen = any(d == "RELEASE_HOLD" for d in dirs)

        passed = bool(
            rc1 == 0
            and rc2 == 0
            and yield_bay_seen
            and release_seen
            and max_y_amr2 >= 1.00
            and dist1 <= 0.45
            and dist2 <= 0.45
            and min_center_dist >= 1.05
        )

        report = {
            "scenario": "S7_NARROW_CORRIDOR_FLEET_DEADLOCK",
            "passed": passed,
            "amr1_exit_code": int(rc1),
            "amr2_exit_code": int(rc2),
            "amr1_final_gt_pose": [round(gt1[0], 3), round(gt1[1], 3)],
            "amr2_final_gt_pose": [round(gt2[0], 3), round(gt2[1], 3)],
            "amr1_goal_dist_m": round(dist1, 3),
            "amr2_goal_dist_m": round(dist2, 3),
            "amr2_max_bay_y_m": round(max_y_amr2, 3),
            "min_inter_robot_center_dist_m": round(min_center_dist, 3),
            "amr2_directives": mon.amr2_directives,
            "elapsed_s": round(time.time() - t_run0, 2),
        }

        os.makedirs(os.path.dirname(os.path.abspath(args.out_json)), exist_ok=True)
        with open(args.out_json, "w", encoding="utf-8") as f:
            json.dump(report, f, indent=2)
        print("STAGE3_S7_RESULT:", json.dumps(report), flush=True)
        return 0 if passed else 1
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        th.join(timeout=2.0)
        try:
            mon.destroy_node()
        except Exception:
            pass


if __name__ == "__main__":
    sys.exit(main())
