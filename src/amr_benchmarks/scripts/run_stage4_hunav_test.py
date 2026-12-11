#!/usr/bin/env python3
"""Stage 4 Live Verification (S8_HUNAV_CROWD): HuNavSim 2.0 Pedestrians + Gazebo LiDAR + Nav2 + Evaluator."""

import argparse
import glob
import json
import math
import os
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from hunav_msgs.msg import Agents
from hunav_msgs.srv import StartEvaluation
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty


def _yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class HunavVerifierNode(Node):
    def __init__(self) -> None:
        super().__init__(
            "stage4_hunav_verifier",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self.agents: Agents | None = None
        self.init_agent_pos: dict[int, tuple[float, float]] = {}
        self.max_agent_disp: dict[int, float] = {}
        self.gt_pose: tuple[float, float, float] | None = None
        self.lidar_human_hits: int = 0
        self.min_robot_human_dist: float = 999.0
        self.collisions: int = 0

        self.create_subscription(Agents, "/human_states", self._on_agents, 10)
        self.create_subscription(Odometry, "/amr_1/ground_truth/odom", self._on_odom, 10)
        scan_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(LaserScan, "/amr_1/scan", self._on_scan, scan_qos)

        self.nav_cli = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.bt_state_cli = self.create_client(GetState, "/bt_navigator/get_state")
        self.start_eval_cli = self.create_client(StartEvaluation, "/hunav_start_recording")
        self.stop_eval_cli = self.create_client(Empty, "/hunav_stop_recording")

    def _on_agents(self, msg: Agents) -> None:
        self.agents = msg
        for a in msg.agents:
            p = (float(a.position.position.x), float(a.position.position.y))
            if a.id not in self.init_agent_pos:
                self.init_agent_pos[a.id] = p
                self.max_agent_disp[a.id] = 0.0
            else:
                x0, y0 = self.init_agent_pos[a.id]
                d = math.hypot(p[0] - x0, p[1] - y0)
                self.max_agent_disp[a.id] = max(self.max_agent_disp[a.id], d)

            if self.gt_pose is not None:
                rx, ry, _ = self.gt_pose
                dist = math.hypot(p[0] - rx, p[1] - ry)
                if dist < self.min_robot_human_dist:
                    self.min_robot_human_dist = dist
                if dist < 0.45:
                    self.collisions += 1

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        y = _yaw_from_quat(msg.pose.pose.orientation)
        self.gt_pose = (float(p.x), float(p.y), y)

    def _on_scan(self, msg: LaserScan) -> None:
        if self.gt_pose is None or self.agents is None or not self.agents.agents:
            return
        rx, ry, ryaw = self.gt_pose
        # Offset lidar mount (x=0.16m in base frame)
        lx = rx + 0.16 * math.cos(ryaw)
        ly = ry + 0.16 * math.sin(ryaw)
        ang = msg.angle_min
        step = max(1, len(msg.ranges) // 180)
        for i in range(0, len(msg.ranges), step):
            r = msg.ranges[i]
            if math.isfinite(r) and msg.range_min < r < msg.range_max - 0.05:
                wx = lx + r * math.cos(ryaw + ang)
                wy = ly + r * math.sin(ryaw + ang)
                for a in self.agents.agents:
                    if math.hypot(wx - a.position.position.x, wy - a.position.position.y) <= 0.40:
                        self.lidar_human_hits += 1
                        break
            ang += msg.angle_increment * step


def _wait_future(fut, timeout_s: float = 10.0) -> bool:
    t0 = time.time()
    while not fut.done() and time.time() - t0 < timeout_s:
        time.sleep(0.05)
    return fut.done()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--goal-x", type=float, default=17.50)
    parser.add_argument("--goal-y", type=float, default=-34.00)
    parser.add_argument("--out-json", default="/ws/src/amr_benchmarks/results/stage4_hunav_demo.json")
    args = parser.parse_args()

    os.makedirs("/ws/src/amr_benchmarks/results/hunav", exist_ok=True)
    os.makedirs(os.path.dirname(os.path.abspath(args.out_json)), exist_ok=True)

    rclpy.init()
    node = HunavVerifierNode()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    spin_th = threading.Thread(target=ex.spin, daemon=True)
    spin_th.start()

    try:
        t0 = time.time()
        while time.time() - t0 < 50.0:
            if node.agents and len(node.agents.agents) >= 5 and node.gt_pose is not None:
                break
            time.sleep(0.1)
        if not node.agents or len(node.agents.agents) < 5 or node.gt_pose is None:
            raise RuntimeError("Timed out waiting for HuNavSim 2.0 /human_states and /amr_1/ground_truth/odom")

        bt_ok = False
        while time.time() - t0 < 55.0:
            if node.bt_state_cli.wait_for_service(timeout_sec=1.0):
                fut = node.bt_state_cli.call_async(GetState.Request())
                if _wait_future(fut, 2.0) and fut.result().current_state.id == 3:
                    bt_ok = True
                    break
            time.sleep(0.5)
        if not bt_ok:
            raise RuntimeError("Timed out waiting for /bt_navigator active [3]")

        # Reset motion tracking baseline right once all nodes are steady
        node.init_agent_pos.clear()
        node.max_agent_disp.clear()
        node.min_robot_human_dist = 999.0
        node.collisions = 0
        time.sleep(3.0)

        if node.start_eval_cli.wait_for_service(timeout_sec=5.0):
            ev_req = StartEvaluation.Request()
            ev_req.robot_goal.header.frame_id = "map"
            ev_req.robot_goal.pose.position.x = args.goal_x
            ev_req.robot_goal.pose.position.y = args.goal_y
            ev_req.robot_goal.pose.orientation.w = 1.0
            ev_req.experiment_tag = "hospital_l1_crowd"
            ev_req.run_id = 1
            f_start = node.start_eval_cli.call_async(ev_req)
            _wait_future(f_start, 5.0)

        if not node.nav_cli.wait_for_server(timeout_sec=10.0):
            raise RuntimeError("/navigate_to_pose server unavailable")

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.header.stamp = node.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = args.goal_x
        goal_msg.pose.pose.position.y = args.goal_y
        goal_msg.pose.pose.orientation.w = 1.0

        sf = node.nav_cli.send_goal_async(goal_msg)
        if not _wait_future(sf, 10.0):
            raise RuntimeError("send_goal_async timed out")
        gh = sf.result()
        if not gh.accepted:
            raise RuntimeError("NavigateToPose rejected")

        rf = gh.get_result_async()
        t_nav0 = time.time()
        while not rf.done() and time.time() - t_nav0 < 75.0:
            time.sleep(0.2)
        nav_status = int(rf.result().status) if rf.done() else -1

        if node.stop_eval_cli.wait_for_service(timeout_sec=3.0):
            f_stop = node.stop_eval_cli.call_async(Empty.Request())
            _wait_future(f_stop, 5.0)
        time.sleep(1.0)

        gx, gy, _ = node.gt_pose
        final_dist = math.hypot(args.goal_x - gx, args.goal_y - gy)
        goal_reached = bool(nav_status == 4 or final_dist <= 0.45)
        moving_agents = {aid: round(d, 3) for aid, d in sorted(node.max_agent_disp.items())}
        all_moved = len(moving_agents) == 5 and all(d >= 0.8 for d in moving_agents.values())
        eval_files = sorted(glob.glob("/ws/src/amr_benchmarks/results/hunav/*"))

        result = {
            "scenario": "S8_HUNAV_CROWD",
            "agent_count": len(moving_agents),
            "max_agent_displacements_m": moving_agents,
            "all_agents_moved": all_moved,
            "lidar_human_hits": node.lidar_human_hits,
            "nav_status": nav_status,
            "goal_reached": goal_reached,
            "final_dist_to_goal_m": round(final_dist, 3),
            "min_robot_human_dist_m": round(node.min_robot_human_dist, 3),
            "collisions": node.collisions,
            "evaluator_files": [os.path.basename(p) for p in eval_files],
            "passed": bool(all_moved and node.lidar_human_hits > 0 and goal_reached and node.collisions == 0),
        }
        with open(args.out_json, "w", encoding="utf-8") as f:
            json.dump(result, f, indent=2)
        print("STAGE4_HUNAV_RESULT:", json.dumps(result, indent=2), flush=True)
        return 0 if result["passed"] else 1
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        spin_th.join(timeout=2.0)
        node.destroy_node()


if __name__ == "__main__":
    raise SystemExit(main())
