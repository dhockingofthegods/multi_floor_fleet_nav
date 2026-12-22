#!/usr/bin/env python3
"""Autoware-style Scenario KPI Evaluator running against a live Gazebo + Nav2 stack."""

import argparse
import json
import math
import os
import sys
import time
import yaml

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from amr_msgs.msg import LocalizationHealth
import tf2_ros


def _yaw_from_quat(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def _dist_to_aabb(px: float, py: float, cx: float, cy: float, sx: float, sy: float) -> float:
    dx = max(abs(px - cx) - 0.5 * sx, 0.0)
    dy = max(abs(py - cy) - 0.5 * sy, 0.0)
    return math.hypot(dx, dy)


class ScenarioEvaluator(Node):
    def __init__(self, scenario_name: str, scenario: dict, mode: str) -> None:
        super().__init__(
            f"scenario_evaluator_{scenario_name.lower()}",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self.scenario_name = scenario_name
        self.scenario = scenario
        self.mode = mode

        self.latest_gt: tuple[float, float, float, float] | None = None
        self.latest_health: LocalizationHealth | None = None
        self.cmd_samples: list[tuple[float, float, float]] = []
        self.traj_samples: list[tuple[float, float, float, float, float, float]] = []
        self.health_samples: list[tuple[float, bool, float, float]] = []

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self, spin_thread=False)

        self.nav_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.bt_state_cli = self.create_client(GetState, "/bt_navigator/get_state")
        self.cm_state_cli = self.create_client(GetState, "/collision_monitor/get_state")

        self.create_subscription(Odometry, "/amr_1/ground_truth/odom", self._on_gt, 20)
        self.create_subscription(LocalizationHealth, "/amr_1/localization_health", self._on_health, 20)
        self.create_subscription(Twist, "/amr_1/cmd_vel", self._on_cmd, 30)

    def _sim_now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_gt(self, msg: Odometry) -> None:
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose.position
        yaw = _yaw_from_quat(msg.pose.pose.orientation)
        self.latest_gt = (t, p.x, p.y, yaw)

    def _on_health(self, msg: LocalizationHealth) -> None:
        self.latest_health = msg

    def _on_cmd(self, msg: Twist) -> None:
        t = self._sim_now_sec()
        if t > 0.0:
            self.cmd_samples.append((t, float(msg.linear.x), float(msg.angular.z)))

    def _lookup_est(self) -> tuple[float, float, float] | None:
        try:
            tf = self.tf_buffer.lookup_transform("map", "amr_1/base_footprint", rclpy.time.Time())
            tr = tf.transform.translation
            yaw = _yaw_from_quat(tf.transform.rotation)
            return (tr.x, tr.y, yaw)
        except Exception:
            return None

    def _is_active(self, cli) -> bool:
        if not cli.service_is_ready():
            return False
        fut = cli.call_async(GetState.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=1.0)
        return fut.done() and fut.result().current_state.id == 3

    def wait_ready(self, timeout_wall_s: float = 60.0) -> None:
        t0 = time.time()
        bt_ok = False
        cm_ok = False
        while time.time() - t0 < timeout_wall_s:
            rclpy.spin_once(self, timeout_sec=0.15)
            est = self._lookup_est()
            if (
                est is not None
                and self.latest_gt is not None
                and self.latest_health is not None
                and self.nav_client.server_is_ready()
            ):
                bt_ok = bt_ok or self._is_active(self.bt_state_cli)
                cm_ok = cm_ok or self._is_active(self.cm_state_cli)
                if bt_ok and cm_ok:
                    return
        raise RuntimeError(
            f"Stack not ready after {timeout_wall_s}s "
            f"(est={self._lookup_est() is not None}, gt={self.latest_gt is not None}, "
            f"health={self.latest_health is not None}, bt={bt_ok}, cm={cm_ok})"
        )

    def run_trial(self) -> dict:
        self.wait_ready()
        goal = self.scenario["goal"]
        timeout_s = float(self.scenario.get("timeout_s", 55.0))

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(goal[0])
        goal_msg.pose.pose.position.y = float(goal[1])
        goal_msg.pose.pose.orientation.z = math.sin(0.5 * float(goal[2]))
        goal_msg.pose.pose.orientation.w = math.cos(0.5 * float(goal[2]))

        send_fut = self.nav_client.send_goal_async(goal_msg)
        while not send_fut.done():
            rclpy.spin_once(self, timeout_sec=0.05)

        gh = send_fut.result()
        if not gh.accepted:
            raise RuntimeError("NavigateToPose goal rejected by bt_navigator")

        # Reset recording buffers cleanly right when navigation starts
        self.cmd_samples.clear()
        self.traj_samples.clear()
        self.health_samples.clear()

        result_fut = gh.get_result_async()
        sim_start = self._sim_now_sec()
        wall_start = time.time()
        last_sample_sim = -1.0

        while not result_fut.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            sim_now = self._sim_now_sec()
            if (sim_now - sim_start) > timeout_s or (time.time() - wall_start) > (timeout_s * 1.8 + 15.0):
                cancel_fut = gh.cancel_goal_async()
                rclpy.spin_until_future_complete(self, cancel_fut, timeout_sec=2.0)
                break
            if (sim_now - last_sample_sim) >= 0.05 and self.latest_gt is not None:
                est = self._lookup_est()
                if est is not None:
                    _, gx, gy, gyaw = self.latest_gt
                    ex, ey, eyaw = est
                    self.traj_samples.append((sim_now, gx, gy, gyaw, ex, ey))
                    if self.latest_health is not None:
                        self.health_samples.append((
                            gx,
                            bool(self.latest_health.is_degenerate),
                            float(self.latest_health.degeneracy_ratio),
                            float(self.latest_health.scan_inlier_ratio),
                        ))
                    last_sample_sim = sim_now

        sim_elapsed = max(0.0, self._sim_now_sec() - sim_start)
        status = int(result_fut.result().status) if result_fut.done() else -1
        return self._compute_kpis(status, sim_elapsed)

    def _compute_kpis(self, status: int, elapsed_s: float) -> dict:
        goal = self.scenario["goal"]
        robot_radius = float(self.scenario.get("robot_radius_m", 0.34))
        glass = self.scenario.get("glass_box")
        corridor_x = self.scenario.get("corridor_x_range")
        thresholds = self.scenario.get("thresholds", {})

        if not self.traj_samples:
            raise RuntimeError("No trajectory samples recorded")

        # APE against Gazebo ground truth
        apes = [math.hypot(ex - gx, ey - gy) for _, gx, gy, _, ex, ey in self.traj_samples]
        ape_rmse = math.sqrt(sum(e * e for e in apes) / len(apes))
        ape_max = max(apes)

        # Path length & RPE over ~1.0s intervals
        path_len = 0.0
        rpe_errs = []
        j = 0
        for i in range(1, len(self.traj_samples)):
            t_i, gxi, gyi, _, exi, eyi = self.traj_samples[i]
            _, gxp, gyp, _, _, _ = self.traj_samples[i - 1]
            path_len += math.hypot(gxi - gxp, gyi - gyp)
            while j < i - 1 and (t_i - self.traj_samples[j][0]) > 1.0:
                j += 1
            if (t_i - self.traj_samples[j][0]) >= 0.8:
                _, gxj, gyj, _, exj, eyj = self.traj_samples[j]
                d_gt = math.hypot(gxi - gxj, gyi - gyj)
                d_est = math.hypot(exi - exj, eyi - eyj)
                rpe_errs.append(abs(d_gt - d_est))
        rpe_rmse = math.sqrt(sum(e * e for e in rpe_errs) / len(rpe_errs)) if rpe_errs else 0.0

        end_gx, end_gy = self.traj_samples[-1][1], self.traj_samples[-1][2]
        dist_to_goal = math.hypot(float(goal[0]) - end_gx, float(goal[1]) - end_gy)

        # Glass clearance (exact edge-to-robot-bumper distance)
        min_clearance = 99.0
        glass_collision = False
        if glass:
            cx, cy = float(glass["cx"]), float(glass["cy"])
            sx, sy = float(glass["sx"]), float(glass["sy"])
            clearances = [
                _dist_to_aabb(gx, gy, cx, cy, sx, sy) - robot_radius
                for _, gx, gy, _, _, _ in self.traj_samples
            ]
            min_clearance = min(clearances)
            glass_collision = min_clearance < 0.02

        # Smoothness (RMS jerk) and longitudinal oscillation count from /amr_1/cmd_vel
        lin_jerks = []
        ang_jerks = []
        osc_count = 0
        mean_speed = 0.0
        if len(self.cmd_samples) >= 3:
            mean_speed = sum(abs(c[1]) for c in self.cmd_samples) / len(self.cmd_samples)
            accels = []
            for i in range(1, len(self.cmd_samples)):
                dt = self.cmd_samples[i][0] - self.cmd_samples[i - 1][0]
                if 0.01 <= dt <= 0.25:
                    accels.append((
                        self.cmd_samples[i][0],
                        (self.cmd_samples[i][1] - self.cmd_samples[i - 1][1]) / dt,
                        (self.cmd_samples[i][2] - self.cmd_samples[i - 1][2]) / dt,
                    ))
            for i in range(1, len(accels)):
                dt = accels[i][0] - accels[i - 1][0]
                if 0.01 <= dt <= 0.25:
                    lin_jerks.append((accels[i][1] - accels[i - 1][1]) / dt)
                    ang_jerks.append((accels[i][2] - accels[i - 1][2]) / dt)

            last_sign = 0
            last_flip_t = -10.0
            for t_c, vx, _ in self.cmd_samples:
                if abs(vx) < 0.05:
                    continue
                s = 1 if vx > 0 else -1
                if last_sign != 0 and s != last_sign and (t_c - last_flip_t) > 0.3:
                    osc_count += 1
                    last_flip_t = t_c
                last_sign = s

        rms_lin_jerk = math.sqrt(sum(j * j for j in lin_jerks) / len(lin_jerks)) if lin_jerks else 0.0
        rms_ang_jerk = math.sqrt(sum(j * j for j in ang_jerks) / len(ang_jerks)) if ang_jerks else 0.0

        # Localization health & corridor degeneracy recall
        deg_samples = self.health_samples
        if corridor_x:
            c0, c1 = float(corridor_x[0]), float(corridor_x[1])
            corridor_sub = [h for h in self.health_samples if c0 <= h[0] <= c1]
            if corridor_sub:
                deg_samples = corridor_sub
        deg_rate = (
            sum(1 for h in deg_samples if h[1]) / len(deg_samples) if deg_samples else 0.0
        )
        min_inlier = min((h[3] for h in self.health_samples), default=1.0)

        # Require Nav2 ACTION STATUS_SUCCEEDED so timeouts near the goal cannot falsely pass
        goal_reached = (status == GoalStatus.STATUS_SUCCEEDED)
        passed = (
            (not glass_collision)
            and min_clearance >= float(thresholds.get("min_clearance_m", 0.08))
            and ape_rmse <= float(thresholds.get("max_ape_rmse_m", 0.50))
            and goal_reached
        )
        if "min_deg_trigger_rate" in thresholds:
            passed = passed and (deg_rate >= float(thresholds["min_deg_trigger_rate"]))

        return {
            "scenario": self.scenario_name,
            "mode": self.mode,
            "status": status,
            "goal_reached": bool(goal_reached),
            "kpi_passed": bool(passed),
            "elapsed_s": round(elapsed_s, 2),
            "path_length_m": round(path_len, 2),
            "dist_to_goal_m": round(dist_to_goal, 3),
            "ape_rmse_m": round(ape_rmse, 4),
            "ape_max_m": round(ape_max, 4),
            "rpe_rmse_m": round(rpe_rmse, 4),
            "min_glass_clearance_m": round(min_clearance, 3),
            "glass_collision": bool(glass_collision),
            "rms_linear_jerk_mps3": round(rms_lin_jerk, 3),
            "rms_angular_jerk_rps3": round(rms_ang_jerk, 3),
            "oscillation_count": int(osc_count),
            "mean_speed_mps": round(mean_speed, 3),
            "deg_trigger_rate": round(deg_rate, 3),
            "min_inlier_ratio": round(min_inlier, 3),
        }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--scenario", required=True)
    parser.add_argument("--mode", required=True, choices=["baseline", "baseline_range", "ours"])
    parser.add_argument("--config", required=True)
    parser.add_argument("--out-json", required=True)
    args = parser.parse_args()

    with open(args.config, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    if args.scenario not in cfg["scenarios"]:
        raise KeyError(f"Unknown scenario '{args.scenario}'")

    rclpy.init()
    node = ScenarioEvaluator(args.scenario, cfg["scenarios"][args.scenario], args.mode)
    try:
        result = node.run_trial()
    finally:
        node.destroy_node()
        rclpy.shutdown()

    os.makedirs(os.path.dirname(os.path.abspath(args.out_json)), exist_ok=True)
    with open(args.out_json, "w", encoding="utf-8") as f:
        json.dump(result, f, indent=2)

    print("KPI_RESULT:", json.dumps(result))
    return 0


if __name__ == "__main__":
    sys.exit(main())
