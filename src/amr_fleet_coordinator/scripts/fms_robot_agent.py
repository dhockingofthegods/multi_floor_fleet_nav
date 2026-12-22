#!/usr/bin/env python3
"""Per-robot VDA 5050 Multi-Floor Execution Agent.

Bridges FMS VDA 5050 orders/instantActions to each robot's namespaced Nav2 stack,
3-Gate elevator floor verification, dynamic map switching, battery simulation,
and telemetry heartbeat (VdaRobotState).
"""

import argparse
import math
import os
import sys
import threading
import time
import yaml

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Pose, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import CollisionMonitorState
from nav2_msgs.srv import ClearEntireCostmap, LoadMap
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32
import tf2_ros

from amr_msgs.msg import SafetyState, VdaInstantAction, VdaOrder, VdaRobotState
from amr_msgs.srv import AcquireElevator, VerifyFloor


def _yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _norm_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class MissionAborted(RuntimeError):
    """Raised when an order is cancelled or preempted by E-Stop."""


class FmsRobotAgent(Node):
    def __init__(self, robot_ns: str, config_yaml: str) -> None:
        super().__init__(
            "fms_robot_agent",
            namespace=robot_ns,
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self.ns = robot_ns.strip("/")
        self.cfg = self._load_config(config_yaml)
        self.rcfg = next(r for r in self.cfg["robots"] if r["id"] == self.ns)
        self.lift_cfg = self.cfg["lift"]
        self.lift_name = str(self.lift_cfg["name"])
        self.floor_height_m = float(self.cfg.get("floor_height_m", 8.0))
        self.stations = {s["id"]: s for s in self.cfg.get("stations", [])}

        self.current_floor = int(self.rcfg["start_floor"])
        self.init_x = float(self.rcfg["x"])
        self.init_y = float(self.rcfg["y"])
        self.init_yaw = float(self.rcfg["yaw"])
        self.charger_id = str(self.rcfg.get("charger_station", ""))

        self.lock = threading.RLock()
        self.operating_mode = VdaRobotState.MODE_IDLE
        self.status_text = "Ready"
        self.current_order_id = ""
        self.order_update_id = 0
        self.last_node_id = ""
        self.battery_pct = 98.0 if self.ns == "amr_1" else 95.0
        self.fms_estop = False
        self.paused = False
        self.cancel_requested = False
        self.holding_lift = False
        self.inside_cabin = False

        self.odom_pose: tuple[float, float, float] | None = None
        self.amcl_pose: tuple[float, float, float] | None = None
        self.lin_vel = 0.0
        self.ang_vel = 0.0
        self.safety_estop = False
        self.safety_conf = 1.0
        self.safety_fault_code = "NONE"
        self.cm_action_type = CollisionMonitorState.DO_NOTHING
        self.cm_polygon_name = ""
        self.baro_alt_m: float | None = None

        self.pending_order: VdaOrder | None = None
        self.charge_requested = False
        self.active_goal_handle = None
        self.last_state_sim = 0.0

        self.cb_group = ReentrantCallbackGroup()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Publishers
        self.state_pub = self.create_publisher(VdaRobotState, f"/fleet/vda/{self.ns}/state", 10)
        self.estop_pub = self.create_publisher(Twist, f"/{self.ns}/cmd_vel_estop", 10)
        # All autonomous & elevator maneuvers flow through velocity_smoother -> collision_monitor -> twist_mux.
        self.safe_cmd_pub = self.create_publisher(Twist, f"/{self.ns}/cmd_vel_nav", 10)
        self.init_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, f"/{self.ns}/initialpose", 10
        )

        # Subscriptions
        self.create_subscription(
            VdaOrder, f"/fleet/vda/{self.ns}/order", self._on_order, 10,
            callback_group=self.cb_group,
        )
        self.create_subscription(
            VdaInstantAction, f"/fleet/vda/{self.ns}/instant_actions", self._on_instant_action, 10,
            callback_group=self.cb_group,
        )
        self.create_subscription(
            Odometry, f"/{self.ns}/odometry/filtered", self._on_odom, 10,
            callback_group=self.cb_group,
        )
        self.create_subscription(
            PoseWithCovarianceStamped, f"/{self.ns}/amcl_pose", self._on_amcl, 10,
            callback_group=self.cb_group,
        )
        self.create_subscription(
            SafetyState, f"/{self.ns}/safety_state", self._on_safety, 10,
            callback_group=self.cb_group,
        )
        self.create_subscription(
            Float32, f"/{self.ns}/relocalization/altitude_m",
            lambda m: setattr(self, "baro_alt_m", float(m.data)), 10,
            callback_group=self.cb_group,
        )
        self.create_subscription(
            CollisionMonitorState, f"/{self.ns}/collision_monitor_state",
            self._on_collision_monitor_state, 10,
            callback_group=self.cb_group,
        )

        # Service & Action clients (all namespaced per robot)
        self.nav_cli = ActionClient(
            self, NavigateToPose, f"/{self.ns}/navigate_to_pose", callback_group=self.cb_group
        )
        self.verify_cli = self.create_client(
            VerifyFloor, f"/{self.ns}/verify_floor", callback_group=self.cb_group
        )
        self.load_map_cli = self.create_client(
            LoadMap, f"/{self.ns}/map_server/load_map", callback_group=self.cb_group
        )
        self.clear_local_cli = self.create_client(
            ClearEntireCostmap, f"/{self.ns}/local_costmap/clear_entirely_local_costmap",
            callback_group=self.cb_group,
        )
        self.clear_global_cli = self.create_client(
            ClearEntireCostmap, f"/{self.ns}/global_costmap/clear_entirely_global_costmap",
            callback_group=self.cb_group,
        )
        self.elev_cli = self.create_client(
            AcquireElevator, "/fleet/acquire_elevator", callback_group=self.cb_group
        )

        # Timers (sim-clock aware via node clock)
        self.create_timer(0.2, self._publish_state, clock=self.get_clock())
        self.create_timer(0.05, self._publish_estop_pulse, clock=self.get_clock())

        self._stop_worker = False
        self._worker = threading.Thread(target=self._worker_loop, daemon=True)
        self._worker.start()

        self.get_logger().info(
            f"FmsRobotAgent '{self.ns}' ready (start_floor=L{self.current_floor}, "
            f"pose=({self.init_x:.2f}, {self.init_y:.2f}))"
        )

    @staticmethod
    def _load_config(path: str) -> dict:
        with open(path, "r", encoding="utf-8") as f:
            return yaml.safe_load(f)

    def _sim_now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _abort_reason(self) -> str:
        with self.lock:
            parts = []
            if self.fms_estop:
                parts.append("fms_estop")
            if self.safety_estop:
                parts.append(f"safety_estop={self.safety_fault_code} (q_bar={self.safety_conf:.3f})")
            if self.cancel_requested:
                parts.append("cancel_requested")
            return ", ".join(parts) if parts else "unknown"

    def _sim_sleep(self, duration_s: float, check_abort: bool = False) -> None:
        t0 = self._sim_now()
        while not self._stop_worker and rclpy.ok():
            if check_abort and (self.cancel_requested or self.fms_estop or self.safety_estop):
                raise MissionAborted(f"Interrupted ({self._abort_reason()})")
            now_s = self._sim_now()
            if now_s > 0.0 and (now_s - t0) >= duration_s:
                return
            time.sleep(0.05)

    def _wait_future(self, fut, timeout_sim_s: float = 15.0) -> bool:
        t0 = self._sim_now()
        wall0 = time.time()
        while not fut.done() and not self._stop_worker and rclpy.ok():
            now_s = self._sim_now()
            if now_s > 0.0 and (now_s - t0) >= timeout_sim_s:
                return False
            if (time.time() - wall0) >= max(30.0, timeout_sim_s * 5.0):
                return False
            time.sleep(0.05)
        return fut.done()

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        self.odom_pose = (float(p.x), float(p.y), _yaw_from_quat(msg.pose.pose.orientation))
        self.lin_vel = float(msg.twist.twist.linear.x)
        self.ang_vel = float(msg.twist.twist.angular.z)

    def _on_amcl(self, msg: PoseWithCovarianceStamped) -> None:
        p = msg.pose.pose.position
        self.amcl_pose = (float(p.x), float(p.y), _yaw_from_quat(msg.pose.pose.orientation))

    def _on_safety(self, msg: SafetyState) -> None:
        with self.lock:
            self.safety_estop = bool(msg.estop_active)
            self.safety_conf = float(msg.confidence_score)
            self.safety_fault_code = str(msg.fault_code)

    def _on_collision_monitor_state(self, msg: CollisionMonitorState) -> None:
        with self.lock:
            self.cm_action_type = int(msg.action_type)
            self.cm_polygon_name = str(msg.polygon_name)

    def _on_order(self, msg: VdaOrder) -> None:
        if msg.robot_id != self.ns:
            return
        with self.lock:
            if self.fms_estop or self.safety_estop:
                self.get_logger().warn(f"Ignoring order {msg.order_id} while E-Stop active")
                return
            self.pending_order = msg
            self.cancel_requested = False
            self.paused = False
            self.current_order_id = msg.order_id
            self.order_update_id = int(msg.order_update_id)
            self.status_text = f"Accepted {msg.order_id}"
            self.operating_mode = VdaRobotState.MODE_NAV_PICKUP
        self.get_logger().info(
            f"Order received: {msg.order_id} ({msg.item_name}) "
            f"L{msg.pickup_floor} -> L{msg.dropoff_floor}"
        )

    def _cancel_active_nav(self) -> None:
        gh = self.active_goal_handle
        if gh is not None:
            try:
                gh.cancel_goal_async()
            except Exception:
                pass
            self.active_goal_handle = None

    def _on_instant_action(self, msg: VdaInstantAction) -> None:
        if msg.robot_id not in (self.ns, "ALL"):
            return
        atype = msg.action_type.strip().upper()
        self.get_logger().warn(f"InstantAction: {atype} (id={msg.action_id})")
        with self.lock:
            if atype == "E_STOP":
                self.fms_estop = True
                self.cancel_requested = True
                self.paused = False
                self._cancel_active_nav()
                self.operating_mode = VdaRobotState.MODE_FAULT
                self.status_text = "FMS E-STOP active"
            elif atype == "CLEAR_ESTOP":
                self.fms_estop = False
                if not self.safety_estop:
                    self.operating_mode = VdaRobotState.MODE_IDLE
                    self.current_order_id = ""
                    self.status_text = "E-Stop cleared"
            elif atype == "PAUSE":
                self.paused = True
                self._cancel_active_nav()
                if not (self.fms_estop or self.safety_estop):
                    self.operating_mode = VdaRobotState.MODE_PAUSED
                    self.status_text = "Paused"
            elif atype == "RESUME":
                self.paused = False
                if self.operating_mode == VdaRobotState.MODE_PAUSED:
                    self.status_text = "Resuming..."
            elif atype == "CANCEL_ORDER":
                self.cancel_requested = True
                self.pending_order = None
                self.paused = False
                self._cancel_active_nav()
                if not (self.fms_estop or self.safety_estop):
                    self.current_order_id = ""
                    self.operating_mode = VdaRobotState.MODE_IDLE
                    self.status_text = "Order cancelled"
            elif atype == "START_CHARGING":
                if not (self.fms_estop or self.safety_estop) and not self.current_order_id:
                    self.charge_requested = True

    def _get_map_pose(self) -> tuple[float, float, float]:
        try:
            tf = self.tf_buffer.lookup_transform(
                "map", f"{self.ns}/base_footprint", rclpy.time.Time()
            )
            t = tf.transform.translation
            return (float(t.x), float(t.y), _yaw_from_quat(tf.transform.rotation))
        except Exception:
            if self.amcl_pose is not None:
                return self.amcl_pose
            return (self.init_x, self.init_y, self.init_yaw)

    def _publish_estop_pulse(self) -> None:
        if self.fms_estop:
            self.estop_pub.publish(Twist())

    def _publish_state(self) -> None:
        now_s = self._sim_now()
        if self.last_state_sim > 0.0 and now_s > self.last_state_sim:
            dt = min(1.0, now_s - self.last_state_sim)
            if self.operating_mode == VdaRobotState.MODE_CHARGING:
                self.battery_pct = min(100.0, self.battery_pct + 3.0 * dt)
            elif abs(self.lin_vel) > 0.03 or abs(self.ang_vel) > 0.05:
                self.battery_pct = max(5.0, self.battery_pct - 0.08 * dt)
            else:
                self.battery_pct = max(5.0, self.battery_pct - 0.01 * dt)
        if now_s > 0.0:
            self.last_state_sim = now_s

        x, y, yaw = self._get_map_pose()
        out = VdaRobotState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "map"
        out.robot_id = self.ns
        with self.lock:
            out.current_order_id = self.current_order_id
            out.order_update_id = self.order_update_id
            if self.fms_estop or self.safety_estop:
                out.operating_mode = VdaRobotState.MODE_FAULT
            else:
                out.operating_mode = self.operating_mode
            out.current_floor = int(self.current_floor)
            out.estop_active = bool(self.fms_estop or self.safety_estop)
            out.localization_confidence = float(self.safety_conf)
            out.safety_fault_code = (
                "FMS_ESTOP" if self.fms_estop else self.safety_fault_code
            )
            out.last_node_id = self.last_node_id
            out.status_text = self.status_text

        out.pose.position.x = x
        out.pose.position.y = y
        out.pose.position.z = (self.current_floor - 1) * self.floor_height_m
        out.pose.orientation.z = math.sin(0.5 * yaw)
        out.pose.orientation.w = math.cos(0.5 * yaw)
        out.linear_vel = float(self.lin_vel)
        out.angular_vel = float(self.ang_vel)
        out.battery_pct = float(self.battery_pct)
        out.driving = bool(abs(self.lin_vel) > 0.03 or abs(self.ang_vel) > 0.05)
        out.connected = True
        self.state_pub.publish(out)

    def _stop_safe_cmd(self, wait_settle: bool = False) -> None:
        self.safe_cmd_pub.publish(Twist())
        if wait_settle:
            t0 = self._sim_now()
            while (
                not self._stop_worker
                and rclpy.ok()
                and abs(self.lin_vel) >= 0.03
                and (self._sim_now() - t0) < 0.8
            ):
                self.safe_cmd_pub.publish(Twist())
                time.sleep(0.05)

    def _drive_straight_odom(self, dist_m: float, speed: float = 0.42, timeout_s: float = 25.0) -> None:
        t0 = self._sim_now()
        while self.odom_pose is None and (self._sim_now() - t0) < 5.0:
            time.sleep(0.05)
        assert self.odom_pose is not None
        x0, y0, _ = self.odom_pose
        t_last = self._sim_now()
        active_elapsed = 0.0
        total_elapsed = 0.0
        hard_timeout_s = max(60.0, timeout_s * 2.5)
        yielding = False
        prev_status = self.status_text
        while not self._stop_worker and rclpy.ok():
            if self.cancel_requested or self.fms_estop or self.safety_estop:
                self._stop_safe_cmd()
                raise MissionAborted("drive_straight_odom aborted")
            if self.paused:
                self._stop_safe_cmd()
                t_last = self._sim_now()
                time.sleep(0.1)
                continue
            now_s = self._sim_now()
            dt = max(0.0, now_s - t_last)
            t_last = now_s
            total_elapsed += dt
            x, y, _ = self.odom_pose
            rem = dist_m - math.hypot(x - x0, y - y0)
            if rem <= 0.04:
                if yielding:
                    self.status_text = prev_status
                self._stop_safe_cmd(wait_settle=True)
                return
            with self.lock:
                cm_act = self.cm_action_type
                cm_poly = self.cm_polygon_name
            if cm_act == CollisionMonitorState.STOP:
                if not yielding:
                    yielding = True
                    prev_status = self.status_text
                    self.get_logger().warn(
                        f"Yielding during elevator maneuver: CollisionMonitor STOP ({cm_poly})"
                    )
                self.status_text = f"Yielding to obstacle ({cm_poly})"
            else:
                if yielding:
                    yielding = False
                    self.status_text = prev_status
                active_elapsed += dt
            if active_elapsed > timeout_s or total_elapsed > hard_timeout_s:
                if yielding:
                    self.status_text = prev_status
                self._stop_safe_cmd()
                raise RuntimeError(
                    f"drive_straight_odom({dist_m}m) timed out "
                    f"(active={active_elapsed:.1f}s, total={total_elapsed:.1f}s, rem={rem:.2f}m)"
                )
            tw = Twist()
            tw.linear.x = max(0.14, min(speed, 0.9 * rem))
            self.safe_cmd_pub.publish(tw)
            time.sleep(0.05)

    def _rotate_to_odom_delta(self, delta_yaw: float, timeout_s: float = 22.0) -> None:
        assert self.odom_pose is not None
        prev_yaw = self.odom_pose[2]
        accum = 0.0
        t0 = self._sim_now()
        while not self._stop_worker and rclpy.ok():
            if self.cancel_requested or self.fms_estop or self.safety_estop:
                self._stop_safe_cmd()
                raise MissionAborted("rotate_to_odom_delta aborted")
            if self.paused:
                self._stop_safe_cmd()
                time.sleep(0.1)
                continue
            cur_yaw = self.odom_pose[2]
            accum += _norm_angle(cur_yaw - prev_yaw)
            prev_yaw = cur_yaw
            rem = delta_yaw - accum
            if abs(rem) <= 0.05:
                self._stop_safe_cmd(wait_settle=True)
                return
            if (self._sim_now() - t0) > timeout_s:
                self._stop_safe_cmd()
                raise RuntimeError(f"rotate_to_odom_delta({delta_yaw:.2f}) timed out")
            tw = Twist()
            wz = max(-0.85, min(0.85, 1.4 * rem))
            if abs(wz) < 0.25:
                wz = math.copysign(0.25, rem)
            tw.angular.z = wz
            self.safe_cmd_pub.publish(tw)
            time.sleep(0.05)

    def _navigate_to_pose(self, pose: Pose, timeout_sim_s: float = 120.0) -> bool:
        while self.paused:
            self._sim_sleep(0.2, check_abort=True)
        if not self.nav_cli.wait_for_server(timeout_sec=10.0):
            raise RuntimeError(f"/{self.ns}/navigate_to_pose unavailable")

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose = pose
        if goal.pose.pose.orientation.w == 0.0 and goal.pose.pose.orientation.z == 0.0:
            goal.pose.pose.orientation.w = 1.0

        retries_left = 1
        while not self._stop_worker and rclpy.ok():
            if self.cancel_requested or self.fms_estop or self.safety_estop:
                raise MissionAborted(f"Navigation aborted ({self._abort_reason()})")
            if self.paused:
                self._sim_sleep(0.2, check_abort=True)
                continue

            goal.pose.header.stamp = self.get_clock().now().to_msg()
            sf = self.nav_cli.send_goal_async(goal)
            if not self._wait_future(sf, timeout_sim_s=15.0):
                raise RuntimeError("send_goal_async timed out")
            gh = sf.result()
            if not gh.accepted:
                raise RuntimeError("NavigateToPose goal rejected")
            self.active_goal_handle = gh
            rf = gh.get_result_async()

            t0 = self._sim_now()
            while not rf.done() and not self._stop_worker and rclpy.ok():
                if self.cancel_requested or self.fms_estop or self.safety_estop:
                    self._cancel_active_nav()
                    raise MissionAborted(f"Navigation cancelled/estopped ({self._abort_reason()})")
                if self.paused:
                    self._cancel_active_nav()
                    break
                if (self._sim_now() - t0) > timeout_sim_s:
                    self._cancel_active_nav()
                    return False
                time.sleep(0.1)

            if self.paused:
                continue
            self.active_goal_handle = None
            status = int(rf.result().status)
            if status == 4:
                return True
            if self.cancel_requested or self.fms_estop or self.safety_estop:
                raise MissionAborted(f"Navigation aborted ({self._abort_reason()})")
            if retries_left > 0:
                retries_left -= 1
                self.get_logger().warn(
                    f"NavigateToPose ended with status={status}; clearing costmaps and retrying once"
                )
                self._clear_costmaps()
                self._sim_sleep(0.5, check_abort=True)
                continue
            return False
        return False

    def _call_elev_service(
        self,
        phase: int,
        from_floor: int,
        to_floor: int,
        release: bool = False,
        timeout_sim_s: float = 5.0,
    ):
        if not self.elev_cli.service_is_ready():
            return None
        req = AcquireElevator.Request()
        req.robot_id = self.ns
        req.from_floor = int(from_floor)
        req.to_floor = int(to_floor)
        req.release = bool(release)
        req.phase = int(phase)
        fut = self.elev_cli.call_async(req)
        if self._wait_future(fut, timeout_sim_s=timeout_sim_s):
            return fut.result()
        return None

    def _release_elevator(self, floor_id: int) -> None:
        if not self.holding_lift:
            return
        self._call_elev_service(
            AcquireElevator.Request.PHASE_RELEASE,
            floor_id,
            floor_id,
            release=True,
            timeout_sim_s=5.0,
        )
        self.holding_lift = False

    def _wait_elev_phase(
        self,
        phase: int,
        from_floor: int,
        to_floor: int,
        desc: str,
        timeout_sim_s: float = 90.0,
    ) -> None:
        t0 = self._sim_now()
        last_log_wall = time.time()
        while not self._stop_worker and rclpy.ok():
            if self.cancel_requested or self.fms_estop or self.safety_estop:
                raise MissionAborted(f"Elevator wait aborted ({self._abort_reason()})")
            resp = self._call_elev_service(phase, from_floor, to_floor, timeout_sim_s=5.0)
            wall_now = time.time()
            if resp is not None:
                if not resp.granted:
                    raise RuntimeError(
                        f"Lost {self.lift_name} reservation during {desc}: "
                        f"holder={resp.holder_robot_id}, phase={resp.lift_phase}, msg={resp.message}"
                    )
                if resp.ready:
                    self.get_logger().info(
                        f"{self.lift_name} FMS {desc} READY: phase={resp.lift_phase} ({resp.message})"
                    )
                    return
                if (wall_now - last_log_wall) >= 3.0:
                    self.get_logger().info(
                        f"{self.lift_name} FMS {desc}: phase={resp.lift_phase}, msg={resp.message}"
                    )
                    last_log_wall = wall_now
            elif (wall_now - last_log_wall) >= 3.0:
                self.get_logger().info(f"{self.lift_name} FMS {desc}: waiting for dispatcher service...")
                last_log_wall = wall_now

            if (self._sim_now() - t0) > timeout_sim_s:
                raise RuntimeError(f"Timed out waiting for FMS {self.lift_name} ({desc})")
            self._sim_sleep(0.25, check_abort=True)

    def _clear_costmaps(self) -> None:
        for cli in (self.clear_local_cli, self.clear_global_cli):
            if cli.service_is_ready():
                cf = cli.call_async(ClearEntireCostmap.Request())
                self._wait_future(cf, timeout_sim_s=4.0)

    def _switch_map_and_reset_amcl(self, floor_id: int, x: float, y: float, yaw: float) -> None:
        loc_share = get_package_share_directory("amr_localization")
        map_url = os.path.join(loc_share, "maps", f"rmf_hotel_L{floor_id}.yaml")
        req = LoadMap.Request()
        req.map_url = map_url
        fut = self.load_map_cli.call_async(req)
        if not self._wait_future(fut, timeout_sim_s=15.0) or fut.result().result != LoadMap.Response.RESULT_SUCCESS:
            raise RuntimeError(f"LoadMap failed for {map_url}")
        self._clear_costmaps()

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
            self._sim_sleep(0.1)
        self._sim_sleep(2.0)

    def _align_to_map_yaw(self, target_yaw: float, tol: float = 0.04, timeout_s: float = 15.0) -> None:
        t0 = self._sim_now()
        while not self._stop_worker and rclpy.ok():
            if self.cancel_requested or self.fms_estop or self.safety_estop:
                self._stop_safe_cmd()
                raise MissionAborted("align_to_map_yaw aborted")
            if self.paused:
                self._stop_safe_cmd()
                time.sleep(0.1)
                continue
            _, _, cur_yaw = self._get_map_pose()
            err = _norm_angle(target_yaw - cur_yaw)
            if abs(err) <= tol:
                self._stop_safe_cmd(wait_settle=True)
                return
            if (self._sim_now() - t0) > timeout_s:
                self._stop_safe_cmd()
                raise RuntimeError(f"align_to_map_yaw({target_yaw:.2f}) timed out (err={err:.2f})")
            tw = Twist()
            wz = max(-0.75, min(0.75, 1.8 * err))
            if abs(wz) < 0.18:
                wz = math.copysign(0.18, err)
            tw.angular.z = wz
            self.safe_cmd_pub.publish(tw)
            time.sleep(0.05)

    def _drive_to_map_point(self, tx: float, ty: float, speed: float = 0.40, tol: float = 0.10, timeout_s: float = 25.0) -> None:
        t_last = self._sim_now()
        active_elapsed = 0.0
        total_elapsed = 0.0
        hard_timeout_s = max(60.0, timeout_s * 2.5)
        yielding = False
        prev_status = self.status_text
        while not self._stop_worker and rclpy.ok():
            if self.cancel_requested or self.fms_estop or self.safety_estop:
                self._stop_safe_cmd()
                raise MissionAborted("drive_to_map_point aborted")
            if self.paused:
                self._stop_safe_cmd()
                t_last = self._sim_now()
                time.sleep(0.1)
                continue
            now_s = self._sim_now()
            dt = max(0.0, now_s - t_last)
            t_last = now_s
            total_elapsed += dt
            x, y, yaw = self._get_map_pose()
            dx = tx - x
            dy = ty - y
            dist = math.hypot(dx, dy)
            if dist <= tol:
                if yielding:
                    self.status_text = prev_status
                self._stop_safe_cmd(wait_settle=True)
                return
            with self.lock:
                cm_act = self.cm_action_type
                cm_poly = self.cm_polygon_name
            if cm_act == CollisionMonitorState.STOP:
                if not yielding:
                    yielding = True
                    prev_status = self.status_text
                    self.get_logger().warn(
                        f"Yielding during elevator maneuver: CollisionMonitor STOP ({cm_poly})"
                    )
                self.status_text = f"Yielding to obstacle ({cm_poly})"
            else:
                if yielding:
                    yielding = False
                    self.status_text = prev_status
                active_elapsed += dt
            if active_elapsed > timeout_s or total_elapsed > hard_timeout_s:
                if yielding:
                    self.status_text = prev_status
                self._stop_safe_cmd()
                raise RuntimeError(
                    f"drive_to_map_point({tx:.2f},{ty:.2f}) timed out "
                    f"(active={active_elapsed:.1f}s, total={total_elapsed:.1f}s, rem={dist:.2f}m)"
                )
            heading_err = _norm_angle(math.atan2(dy, dx) - yaw)
            tw = Twist()
            if abs(heading_err) > 0.35:
                wz = max(-0.7, min(0.7, 1.6 * heading_err))
                tw.angular.z = math.copysign(max(0.18, abs(wz)), heading_err)
            else:
                tw.linear.x = max(0.12, min(speed, 0.9 * dist))
                tw.angular.z = max(-0.6, min(0.6, 1.6 * heading_err))
            self.safe_cmd_pub.publish(tw)
            time.sleep(0.05)

    def _transfer_floor(self, target_floor: int) -> None:
        if self.current_floor == target_floor:
            return
        staging_pose = Pose()
        staging_pose.position.x = float(self.lift_cfg.get("staging_x", 17.50))
        staging_pose.position.y = float(self.lift_cfg.get("staging_y", -21.80))
        staging_pose.orientation.w = 1.0

        wait_pose = Pose()
        wait_pose.position.x = float(self.lift_cfg["wait_x"])
        wait_pose.position.y = float(self.lift_cfg["wait_y"])
        enter_yaw = float(self.lift_cfg["enter_yaw"])
        exit_yaw = float(self.lift_cfg["exit_yaw"])
        cabin_x = float(self.lift_cfg["cabin_x"])
        cabin_y = float(self.lift_cfg["cabin_y"])
        wait_pose.orientation.z = math.sin(0.5 * enter_yaw)
        wait_pose.orientation.w = math.cos(0.5 * enter_yaw)

        # Reserve elevator BEFORE entering doorway to avoid doorway deadlock
        self.status_text = f"Reserving {self.lift_name} (L{self.current_floor}->L{target_floor})"
        resp = self._call_elev_service(
            AcquireElevator.Request.PHASE_RESERVE,
            self.current_floor,
            target_floor,
            timeout_sim_s=5.0,
        )
        if resp is None or not resp.granted:
            holder = resp.holder_robot_id if resp is not None else "unknown"
            self.get_logger().info(
                f"{self.lift_name} busy (holder={holder}); staging at "
                f"({staging_pose.position.x:.2f}, {staging_pose.position.y:.2f}) on L{self.current_floor}"
            )
            self.status_text = f"Staging for {self.lift_name} (held by {holder})"
            if not self._navigate_to_pose(staging_pose):
                raise RuntimeError(f"Failed navigating to {self.lift_name} staging on L{self.current_floor}")
            self.operating_mode = VdaRobotState.MODE_ELEVATOR_WAIT
            while not self._stop_worker and rclpy.ok():
                if self.cancel_requested or self.fms_estop or self.safety_estop:
                    raise MissionAborted("Aborted waiting at elevator staging")
                resp = self._call_elev_service(
                    AcquireElevator.Request.PHASE_RESERVE,
                    self.current_floor,
                    target_floor,
                    timeout_sim_s=5.0,
                )
                if resp is not None and resp.granted:
                    break
                holder = resp.holder_robot_id if resp is not None else "unknown"
                self.status_text = f"Staging for {self.lift_name} (held by {holder})"
                self._sim_sleep(0.5, check_abort=True)

        self.holding_lift = True
        self.get_logger().info(
            f"Reserved {self.lift_name} via FMS (L{self.current_floor}->L{target_floor}); "
            f"heading to wait_pose while FMS summons cabin"
        )
        try:
            self.status_text = f"Heading to {self.lift_name} (L{self.current_floor})"
            if not self._navigate_to_pose(wait_pose):
                raise RuntimeError(f"Failed navigating to {self.lift_name} lobby on L{self.current_floor}")

            self.operating_mode = VdaRobotState.MODE_ELEVATOR_WAIT
            self.status_text = f"Waiting FMS/BMS {self.lift_name} at L{self.current_floor}"
            self._wait_elev_phase(
                AcquireElevator.Request.PHASE_WAIT_BOARDING,
                self.current_floor,
                target_floor,
                f"boarding L{self.current_floor}",
            )

            self.operating_mode = VdaRobotState.MODE_ELEVATOR_RIDE
            self.status_text = f"Boarding {self.lift_name}"
            self.get_logger().info(
                f"Boarding {self.lift_name} cabin ({cabin_x:.2f}, {cabin_y:.2f}) from L{self.current_floor}"
            )
            # Closed-loop alignment into cabin center avoids open-loop yaw drift from Nav2 goal tolerance
            self._drive_to_map_point(cabin_x, cabin_y, speed=0.40, tol=0.10)
            self.inside_cabin = True
            self._align_to_map_yaw(exit_yaw, tol=0.05)

            verified = False
            expected_dz = (target_floor - 1) * self.floor_height_m
            for attempt in range(3):
                self.status_text = f"Riding {self.lift_name} L{self.current_floor}->L{target_floor}"
                self._wait_elev_phase(
                    AcquireElevator.Request.PHASE_BOARDED_RIDE,
                    self.current_floor,
                    target_floor,
                    f"ride L{self.current_floor}->L{target_floor}",
                )
                self._sim_sleep(1.5, check_abort=True)
                if not self.verify_cli.service_is_ready():
                    raise RuntimeError(f"/{self.ns}/verify_floor unavailable")
                vreq = VerifyFloor.Request()
                vreq.robot_id = self.ns
                vreq.expected_floor = int(target_floor)
                vreq.expected_delta_z = float(expected_dz)
                vreq.measured_delta_z = float(self.baro_alt_m or 0.0)
                vf = self.verify_cli.call_async(vreq)
                if self._wait_future(vf, timeout_sim_s=15.0) and vf.result().approved_to_exit:
                    verified = True
                    self.get_logger().info(
                        f"3-Gate VerifyFloor APPROVED on L{target_floor} "
                        f"(attempt={attempt + 1}, dz={vreq.measured_delta_z:.2f}m)"
                    )
                    break
                self.get_logger().warn(f"3-Gate VerifyFloor BLOCKED on attempt {attempt + 1}; retrying...")
            if not verified:
                raise RuntimeError(f"3-Gate Floor Verification failed for L{target_floor}")

            self._switch_map_and_reset_amcl(target_floor, cabin_x, cabin_y, exit_yaw)
            self.current_floor = target_floor
            self.status_text = f"Exiting {self.lift_name} on L{target_floor}"
            self._drive_straight_odom(2.55, speed=0.45)
            self.inside_cabin = False
            self._clear_costmaps()
        finally:
            if not self.inside_cabin and self.holding_lift:
                self._release_elevator(self.current_floor)
                self.get_logger().info(f"Released {self.lift_name} lock on L{self.current_floor}")

    def _execute_order(self, order: VdaOrder) -> None:
        try:
            # 1. Pickup leg
            self.operating_mode = VdaRobotState.MODE_NAV_PICKUP
            if self.current_floor != int(order.pickup_floor):
                self._transfer_floor(int(order.pickup_floor))
            self.status_text = f"To pickup: {order.pickup_station} (L{order.pickup_floor})"
            if not self._navigate_to_pose(order.pickup_pose):
                raise RuntimeError("Pickup navigation failed")
            self.last_node_id = order.pickup_station

            if order.task_type == VdaOrder.TASK_DELIVERY:
                # 2. Loading dwell
                self.operating_mode = VdaRobotState.MODE_LOADING
                self.status_text = f"Loading: {order.item_name}"
                self._sim_sleep(2.0, check_abort=True)

                # 3. Dropoff leg
                self.operating_mode = VdaRobotState.MODE_NAV_DROPOFF
                if self.current_floor != int(order.dropoff_floor):
                    self._transfer_floor(int(order.dropoff_floor))
                self.status_text = f"Delivering to: {order.dropoff_station} (L{order.dropoff_floor})"
                if not self._navigate_to_pose(order.dropoff_pose):
                    raise RuntimeError("Dropoff navigation failed")
                self.last_node_id = order.dropoff_station

                # 4. Unloading dwell
                self.operating_mode = VdaRobotState.MODE_UNLOADING
                self.status_text = f"Unloading: {order.item_name}"
                self._sim_sleep(2.0, check_abort=True)

            with self.lock:
                self.current_order_id = ""
                self.operating_mode = VdaRobotState.MODE_IDLE
                self.status_text = f"DONE:{order.order_id}"
            self.get_logger().info(f"Completed order {order.order_id}!")
            self._sim_sleep(1.2)
            with self.lock:
                if self.status_text == f"DONE:{order.order_id}":
                    self.status_text = "Ready"
        except MissionAborted as exc:
            self.get_logger().warn(f"Order {order.order_id} aborted: {exc} [{self._abort_reason()}]")
            if not self.inside_cabin:
                self._release_elevator(self.current_floor)
            with self.lock:
                if not (self.fms_estop or self.safety_estop):
                    self.current_order_id = ""
                    self.operating_mode = VdaRobotState.MODE_IDLE
                    self.status_text = "Aborted"
        except Exception as exc:
            self.get_logger().error(f"Order {order.order_id} FAILED: {exc}")
            if not self.inside_cabin:
                self._release_elevator(self.current_floor)
            with self.lock:
                self.current_order_id = ""
                self.operating_mode = VdaRobotState.MODE_IDLE
                self.status_text = f"FAILED:{order.order_id}"
            self._sim_sleep(1.2)

    def _go_charge(self) -> None:
        st = self.stations.get(self.charger_id)
        if not st:
            return
        try:
            self.operating_mode = VdaRobotState.MODE_NAV_PICKUP
            if self.current_floor != int(st["floor"]):
                self._transfer_floor(int(st["floor"]))
            p = Pose()
            p.position.x = float(st["x"])
            p.position.y = float(st["y"])
            yaw = float(st.get("yaw", 0.0))
            p.orientation.z = math.sin(0.5 * yaw)
            p.orientation.w = math.cos(0.5 * yaw)
            self.status_text = f"Heading to charger {self.charger_id}"
            if self._navigate_to_pose(p):
                with self.lock:
                    self.operating_mode = VdaRobotState.MODE_CHARGING
                    self.status_text = f"Charging at {self.charger_id}"
        except MissionAborted:
            pass
        except Exception as exc:
            self.get_logger().error(f"Charge navigation failed: {exc}")
            with self.lock:
                self.operating_mode = VdaRobotState.MODE_IDLE
                self.status_text = "Charge failed"

    def _worker_loop(self) -> None:
        # Wait briefly for sim clock before accepting work
        while not self._stop_worker and rclpy.ok() and self._sim_now() == 0.0:
            time.sleep(0.1)
        while not self._stop_worker and rclpy.ok():
            order = None
            do_charge = False
            with self.lock:
                if self.pending_order is not None and not (self.fms_estop or self.safety_estop):
                    order = self.pending_order
                    self.pending_order = None
                    self.charge_requested = False
                elif self.charge_requested and not self.current_order_id:
                    do_charge = True
                    self.charge_requested = False
            if order is not None:
                self._execute_order(order)
            elif do_charge:
                self._go_charge()
            else:
                time.sleep(0.1)

    def stop(self) -> None:
        self._stop_worker = True
        self._cancel_active_nav()
        self._stop_safe_cmd()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot-ns", required=True)
    parser.add_argument("--config-yaml", default="")
    args, ros_args = parser.parse_known_args()

    cfg_path = args.config_yaml
    if not cfg_path:
        cfg_path = os.path.join(
            get_package_share_directory("amr_fleet_coordinator"),
            "config",
            "hospital_fms_stations.yaml",
        )

    rclpy.init(args=ros_args)
    node = FmsRobotAgent(args.robot_ns, cfg_path)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
