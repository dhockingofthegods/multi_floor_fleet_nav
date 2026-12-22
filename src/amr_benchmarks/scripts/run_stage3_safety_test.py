#!/usr/bin/env python3
"""Stage 3 Live Test 1 (S6_FAULT_MRM_BLACKBOX): Safety Guardian MRM E-Stop, Recovery & MCAP Blackbox."""

import argparse
import json
import math
import os
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from amr_msgs.msg import LocalizationHealth, SafetyState
from amr_msgs.srv import InjectFault


class Stage3SafetyEvaluator(Node):
    def __init__(self) -> None:
        super().__init__(
            "stage3_safety_evaluator",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self.safety_state: SafetyState | None = None
        self.health: LocalizationHealth | None = None
        self.gt_speed: float = 0.0
        self.gt_pose: tuple[float, float, float] | None = None

        self.create_subscription(
            SafetyState, "/amr_1/safety_state", lambda m: setattr(self, "safety_state", m), 10
        )
        self.create_subscription(
            LocalizationHealth, "/amr_1/localization_health", lambda m: setattr(self, "health", m), 10
        )
        self.create_subscription(Odometry, "/amr_1/ground_truth/odom", self._on_gt, 10)

        self.bt_cli = self.create_client(GetState, "/bt_navigator/get_state")
        self.inject_cli = self.create_client(InjectFault, "/amr_1/inject_fault")
        self.nav_cli = ActionClient(self, NavigateToPose, "/navigate_to_pose")

    def _sim_now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_gt(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        t = msg.twist.twist
        self.gt_pose = (float(p.x), float(p.y), float(p.z))
        self.gt_speed = math.hypot(float(t.linear.x), float(t.linear.y))

    def wait_ready(self, timeout_s: float = 75.0) -> None:
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            bt_ok = False
            if self.bt_cli.service_is_ready():
                f = self.bt_cli.call_async(GetState.Request())
                tw = time.time()
                while not f.done() and time.time() - tw < 1.0:
                    time.sleep(0.05)
                bt_ok = f.done() and f.result().current_state.id == 3
            if (
                bt_ok
                and self.safety_state is not None
                and self.health is not None
                and self.gt_pose is not None
                and self.inject_cli.service_is_ready()
                and self.nav_cli.server_is_ready()
            ):
                print(
                    f"Ready at t+{time.time() - t0:.1f}s: safety_state={self.safety_state.state}, "
                    f"q_bar={self.safety_state.confidence_score:.3f}",
                    flush=True,
                )
                return
            time.sleep(0.2)
        raise RuntimeError("Stage3SafetyEvaluator dependencies not ready within timeout")

    def send_nav_goal(self, x: float, y: float, yaw: float):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(0.5 * yaw)
        goal.pose.pose.orientation.w = math.cos(0.5 * yaw)
        sf = self.nav_cli.send_goal_async(goal)
        t0 = time.time()
        while not sf.done() and time.time() - t0 < 8.0:
            time.sleep(0.05)
        if not sf.done() or not sf.result().accepted:
            raise RuntimeError("Nav2 goal rejected")
        return sf.result()

    def inject_fault(self, fault_type: str, severity: float, duration_sec: float) -> bool:
        req = InjectFault.Request()
        req.robot_id = "amr_1"
        req.fault_type = fault_type
        req.severity = float(severity)
        req.duration_sec = float(duration_sec)
        fut = self.inject_cli.call_async(req)
        t0 = time.time()
        while not fut.done() and time.time() - t0 < 8.0:
            time.sleep(0.05)
        return fut.done() and bool(fut.result().applied)


def _inspect_mcap(mcap_path: str) -> tuple[bool, int, int]:
    bag_dir = os.path.dirname(mcap_path) if mcap_path else ""
    bag_info_ok = False
    bag_msg_count = 0
    mcap_bytes = os.path.getsize(mcap_path) if mcap_path and os.path.isfile(mcap_path) else 0
    if bag_dir and os.path.isdir(bag_dir):
        info_out = subprocess.check_output(["ros2", "bag", "info", bag_dir], text=True)
        bag_info_ok = ("Storage id:        mcap" in info_out) or ("mcap" in info_out)
        for line in info_out.splitlines():
            if line.strip().startswith("Messages:"):
                bag_msg_count = int(line.split(":", 1)[1].strip())
    return bag_info_ok, bag_msg_count, int(mcap_bytes)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out-json", default="/ws/src/amr_benchmarks/results/stage3_s6_fault_mrm.json")
    args = parser.parse_args()

    rclpy.init()
    node = Stage3SafetyEvaluator()
    ex = SingleThreadedExecutor()
    ex.add_node(node)

    def _spin() -> None:
        try:
            ex.spin()
        except Exception:
            pass

    th = threading.Thread(target=_spin, daemon=True)
    th.start()

    report: dict = {"scenario": "S6_FAULT_MRM_BLACKBOX", "passed": False}
    try:
        node.wait_ready()
        report["boot_state"] = int(node.safety_state.state)
        report["boot_estop"] = bool(node.safety_state.estop_active)

        print("1. Sending Nav2 goal (23.80, -35.50) and waiting for robot motion + pre-trigger buffer...", flush=True)
        gh = node.send_nav_goal(23.80, -35.50, -1.5708)

        pre_motion_speed = 0.0
        t_wait = time.time()
        while time.time() - t_wait < 14.0:
            pre_motion_speed = max(pre_motion_speed, node.gt_speed)
            if pre_motion_speed > 0.12 and (time.time() - t_wait) >= 5.0:
                break
            time.sleep(0.1)
        report["pre_fault_max_speed_mps"] = round(pre_motion_speed, 3)

        print("2. Phase A: Injecting upstream LIDAR_OCCLUSION (severity=0.75, duration=6.0s)...", flush=True)
        # Capture sim timestamp BEFORE inject_fault RPC so latency never collapses to 0.0
        t_inj_sim = node._sim_now()
        assert node.inject_fault("LIDAR_OCCLUSION", 0.75, 6.0)
        t_inj_wall = time.time()
        crit_time_s = None
        stop_time_s = None
        crit_fault_code = ""

        while time.time() - t_inj_wall < 12.0:
            st = node.safety_state
            if st is not None and st.state == SafetyState.CRITICAL_LOST and st.estop_active:
                now_sim = node._sim_now()
                if crit_time_s is None:
                    crit_time_s = max(0.0, now_sim - t_inj_sim)
                    crit_fault_code = st.fault_code
                if node.gt_speed < 0.05 and stop_time_s is None:
                    stop_time_s = max(0.0, now_sim - t_inj_sim)
                    break
            time.sleep(0.05)

        # Wait up to 10s wall time for async sim-clock MCAP dump callback
        mcap_path = ""
        t_bb = time.time()
        while time.time() - t_bb < 10.0:
            if node.safety_state and node.safety_state.last_blackbox_path:
                mcap_path = node.safety_state.last_blackbox_path
                break
            time.sleep(0.1)

        bag_info_ok, bag_msg_count, mcap_bytes = _inspect_mcap(mcap_path)

        print(
            f"   Phase A trigger: crit_dt={crit_time_s}s (sim), stop_dt={stop_time_s}s (sim), "
            f"fault={crit_fault_code}, mcap={mcap_path} ({mcap_bytes} B, msgs={bag_msg_count})",
            flush=True,
        )

        # Wait for LIDAR_OCCLUSION auto-clear + sim-clock hysteresis recovery -> NOMINAL
        print("3. Waiting for fault auto-clear & intrinsic MRM recovery -> NOMINAL...", flush=True)
        recovered_nominal = False
        t_rec = time.time()
        while time.time() - t_rec < 25.0:
            st = node.safety_state
            if st is not None and st.state == SafetyState.NOMINAL and not st.estop_active:
                recovered_nominal = True
                break
            time.sleep(0.1)
        report["phase_a_occlusion"] = {
            "critical_triggered": crit_time_s is not None,
            "critical_latency_s": round(crit_time_s, 3) if crit_time_s is not None else None,
            "stop_latency_s": round(stop_time_s, 3) if stop_time_s is not None else None,
            "fault_code": crit_fault_code,
            "mcap_file_path": mcap_path,
            "mcap_bytes": int(mcap_bytes),
            "bag_info_valid_mcap": bool(bag_info_ok),
            "bag_message_count": int(bag_msg_count),
            "recovered_to_nominal": bool(recovered_nominal),
        }

        print("4. Phase B: Injecting real AMCL POSE_JUMP (severity=2.5m, duration=5.0s)...", flush=True)
        prev_bb_path = mcap_path
        t_jump_sim = node._sim_now()
        assert node.inject_fault("POSE_JUMP", 2.5, 5.0)
        t_jump_wall = time.time()
        jump_crit_dt = None
        jump_stop_dt = None
        jump_fault = ""
        jump_inlier = 1.0
        while time.time() - t_jump_wall < 15.0:
            st = node.safety_state
            hl = node.health
            if hl is not None:
                jump_inlier = min(jump_inlier, float(hl.scan_inlier_ratio))
            if st is not None and st.state == SafetyState.CRITICAL_LOST and st.estop_active:
                now_sim = node._sim_now()
                if jump_crit_dt is None:
                    jump_crit_dt = max(0.0, now_sim - t_jump_sim)
                    jump_fault = st.fault_code
                if node.gt_speed < 0.05 and jump_stop_dt is None:
                    jump_stop_dt = max(0.0, now_sim - t_jump_sim)
                    break
            time.sleep(0.05)

        jump_mcap_path = ""
        t_jbb = time.time()
        while time.time() - t_jbb < 10.0:
            if (
                node.safety_state
                and node.safety_state.last_blackbox_path
                and node.safety_state.last_blackbox_path != prev_bb_path
            ):
                jump_mcap_path = node.safety_state.last_blackbox_path
                break
            time.sleep(0.1)

        j_bag_ok, j_msg_count, j_mcap_bytes = _inspect_mcap(jump_mcap_path)

        print(
            f"   Phase B trigger: crit_dt={jump_crit_dt}s (sim), stop_dt={jump_stop_dt}s (sim), "
            f"fault={jump_fault}, min_inlier={jump_inlier:.3f}, "
            f"mcap={jump_mcap_path} ({j_mcap_bytes} B, msgs={j_msg_count})",
            flush=True,
        )

        report["phase_b_pose_jump"] = {
            "critical_triggered": jump_crit_dt is not None,
            "critical_latency_s": round(jump_crit_dt, 3) if jump_crit_dt is not None else None,
            "stop_latency_s": round(jump_stop_dt, 3) if jump_stop_dt is not None else None,
            "fault_code": jump_fault,
            "min_scan_inlier_ratio": round(jump_inlier, 3),
            "mcap_file_path": jump_mcap_path,
            "mcap_bytes": int(j_mcap_bytes),
            "bag_info_valid_mcap": bool(j_bag_ok),
            "bag_message_count": int(j_msg_count),
        }

        # Cancel any leftover Nav2 goal cleanly
        try:
            cf = gh.cancel_goal_async()
            tc = time.time()
            while not cf.done() and time.time() - tc < 2.0:
                time.sleep(0.05)
        except Exception:
            pass

        pa = report["phase_a_occlusion"]
        pb = report["phase_b_pose_jump"]
        report["passed"] = bool(
            report["boot_state"] == 0
            and not report["boot_estop"]
            and pa["critical_triggered"]
            and pa["fault_code"] == "LIDAR_OCCLUSION"
            and pa["stop_latency_s"] is not None
            and pa["stop_latency_s"] < 1.8
            and pa["mcap_bytes"] > 0
            and pa["bag_info_valid_mcap"]
            and pa["bag_message_count"] > 0
            and pa["recovered_to_nominal"]
            and pb["critical_triggered"]
            and pb["fault_code"] == "POSE_JUMP"
            and pb["stop_latency_s"] is not None
            and pb["stop_latency_s"] < 2.0
            and pb["mcap_bytes"] > 0
            and pb["bag_info_valid_mcap"]
            and pb["bag_message_count"] > 0
        )

        os.makedirs(os.path.dirname(os.path.abspath(args.out_json)), exist_ok=True)
        with open(args.out_json, "w", encoding="utf-8") as f:
            json.dump(report, f, indent=2)
        print("STAGE3_S6_RESULT:", json.dumps(report), flush=True)
        return 0 if report["passed"] else 1
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        th.join(timeout=2.0)
        try:
            node.destroy_node()
        except Exception:
            pass


if __name__ == "__main__":
    sys.exit(main())
