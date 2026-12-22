#!/usr/bin/env python3
"""Stage 5 Live Verification: Multi-Floor Multi-Robot FMS (Nearest Allocation, Lift1 L1->L3, Failover Re-assign)."""

import argparse
import json
import os
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter

from lifecycle_msgs.srv import GetState

from amr_msgs.msg import FleetOrderStatus, FleetSnapshot, VdaInstantAction, VdaOrder, VdaRobotState
from amr_msgs.srv import InjectFault, SubmitDeliveryOrder


class Stage5FmsVerifier(Node):
    def __init__(self) -> None:
        super().__init__(
            "stage5_fms_verifier",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self.snap: FleetSnapshot | None = None
        self.create_subscription(FleetSnapshot, "/fleet/snapshot", self._on_snap, 10)
        self.action_pub = self.create_publisher(VdaInstantAction, "/fleet/instant_actions", 10)
        self.submit_cli = self.create_client(SubmitDeliveryOrder, "/fleet/submit_delivery_order")
        self.fault_amr2_cli = self.create_client(InjectFault, "/amr_2/inject_fault")
        self.bt1_cli = self.create_client(GetState, "/amr_1/bt_navigator/get_state")
        self.bt2_cli = self.create_client(GetState, "/amr_2/bt_navigator/get_state")

    def _on_snap(self, msg: FleetSnapshot) -> None:
        self.snap = msg

    def _robot(self, rid: str) -> VdaRobotState | None:
        if not self.snap:
            return None
        for r in self.snap.robots:
            if r.robot_id == rid:
                return r
        return None

    def _order(self, oid: str) -> FleetOrderStatus | None:
        if not self.snap:
            return None
        for o in self.snap.orders:
            if o.order_id == oid:
                return o
        return None

    def _bt_active(self, cli) -> bool:
        if not cli.service_is_ready():
            return False
        fut = cli.call_async(GetState.Request())
        t0 = time.time()
        while not fut.done() and time.time() - t0 < 1.5:
            time.sleep(0.05)
        return fut.done() and fut.result().current_state.id == 3

    def wait_fleet_ready(self, timeout_wall_s: float = 150.0) -> None:
        t0 = time.time()
        while time.time() - t0 < timeout_wall_s:
            r1 = self._robot("amr_1")
            r2 = self._robot("amr_2")
            bt1 = self._bt_active(self.bt1_cli)
            bt2 = self._bt_active(self.bt2_cli)
            if (
                bt1 and bt2
                and r1 and r2
                and r1.connected and r2.connected
                and r1.operating_mode == VdaRobotState.MODE_IDLE
                and r2.operating_mode == VdaRobotState.MODE_IDLE
                and self.submit_cli.service_is_ready()
            ):
                print(
                    f"Fleet ready at t+{time.time() - t0:.1f}s: "
                    f"amr_1(L{r1.current_floor}, conf={r1.localization_confidence:.2f}), "
                    f"amr_2(L{r2.current_floor}, conf={r2.localization_confidence:.2f})",
                    flush=True,
                )
                return
            time.sleep(0.5)
        raise RuntimeError("Timed out waiting for amr_1 and amr_2 Nav2 active + MODE_IDLE")

    def submit_order(
        self,
        item: str,
        priority: int,
        p_st: str,
        p_fl: int,
        p_xy: tuple[float, float],
        d_st: str,
        d_fl: int,
        d_xy: tuple[float, float],
        pref: str = "",
    ) -> SubmitDeliveryOrder.Response:
        req = SubmitDeliveryOrder.Request()
        req.item_name = item
        req.task_type = VdaOrder.TASK_DELIVERY
        req.priority = int(priority)
        req.pickup_station = p_st
        req.pickup_floor = int(p_fl)
        req.pickup_pose.position.x = float(p_xy[0])
        req.pickup_pose.position.y = float(p_xy[1])
        req.pickup_pose.orientation.w = 1.0
        req.dropoff_station = d_st
        req.dropoff_floor = int(d_fl)
        req.dropoff_pose.position.x = float(d_xy[0])
        req.dropoff_pose.position.y = float(d_xy[1])
        req.dropoff_pose.orientation.w = 1.0
        req.preferred_robot_id = pref
        fut = self.submit_cli.call_async(req)
        t0 = time.time()
        while not fut.done() and time.time() - t0 < 10.0:
            time.sleep(0.05)
        if not fut.done():
            raise RuntimeError("submit_delivery_order timed out")
        return fut.result()

    def wait_order_done(self, oid: str, timeout_wall_s: float = 240.0) -> FleetOrderStatus:
        t0 = time.time()
        last_print = ""
        while time.time() - t0 < timeout_wall_s:
            o = self._order(oid)
            if o is not None:
                cur = f"{o.status}:{o.assigned_robot_id}:{o.detail}"
                if cur != last_print:
                    print(f"  [{oid} t+{time.time() - t0:.1f}s] {cur}", flush=True)
                    last_print = cur
                if o.status in (
                    FleetOrderStatus.STATUS_COMPLETED,
                    FleetOrderStatus.STATUS_FAILED,
                    FleetOrderStatus.STATUS_CANCELLED,
                ):
                    return o
            time.sleep(0.25)
        raise RuntimeError(f"Timed out waiting for order {oid} completion")

    def send_estop(self, robot_id: str) -> None:
        msg = VdaInstantAction()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.action_id = f"test_estop_{robot_id}"
        msg.robot_id = robot_id
        msg.action_type = "E_STOP"
        self.action_pub.publish(msg)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out-json", default="/ws/src/amr_benchmarks/results/stage5_fms_multifloor.json")
    args = parser.parse_args()

    rclpy.init()
    node = Stage5FmsVerifier()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()

    report: dict = {"scenario": "STAGE5_MULTIFLOOR_FMS", "passed": False}
    try:
        node.wait_fleet_ready()

        # Test A: Nearest-Robot allocation on L2 (custom map pickup -> L2 Nurse Station)
        print("1. Test A: L2 delivery (MAP_POINT -> L2_NURSE_STATION) expecting nearest amr_2...", flush=True)
        ra = node.submit_order(
            "Dịch truyền L2", VdaOrder.PRIORITY_NORMAL,
            "MAP_POINT", 2, (14.00, -24.00),
            "L2_NURSE_STATION", 2, (20.00, -33.00),
        )
        oa = node.wait_order_done(ra.order_id, timeout_wall_s=180.0)
        report["test_a_l2_nearest"] = {
            "order_id": ra.order_id,
            "assigned_robot": ra.assigned_robot_id,
            "final_status": int(oa.status),
            "passed": bool(ra.assigned_robot_id == "amr_2" and oa.status == FleetOrderStatus.STATUS_COMPLETED),
        }

        # Test B: Cross-floor L1 -> L3 delivery via Lift1 + 3-Gate Floor Verification
        print("2. Test B: Cross-floor STAT delivery (L1_PHARMACY -> L3_ICU_WEST) expecting amr_1...", flush=True)
        rb = node.submit_order(
            "Thuốc cấp cứu (STAT)", VdaOrder.PRIORITY_URGENT,
            "L1_PHARMACY", 1, (15.50, -29.50),
            "L3_ICU_WEST", 3, (14.00, -21.00),
        )
        ob = node.wait_order_done(rb.order_id, timeout_wall_s=320.0)
        r1_after = node._robot("amr_1")
        report["test_b_cross_floor_l1_to_l3"] = {
            "order_id": rb.order_id,
            "assigned_robot": rb.assigned_robot_id,
            "final_status": int(ob.status),
            "amr1_final_floor": int(r1_after.current_floor) if r1_after else 0,
            "passed": bool(
                rb.assigned_robot_id == "amr_1"
                and ob.status == FleetOrderStatus.STATUS_COMPLETED
                and r1_after is not None
                and r1_after.current_floor == 3
            ),
        }

        # Test C: Automatic failover re-assignment when amr_2 gets E-STOP during active order
        print("3. Test C: Fault/E-STOP re-assignment (amr_2 -> amr_1)...", flush=True)
        reassign_before = int(node.snap.reassigned_orders) if node.snap else 0
        rc = node.submit_order(
            "Mẫu xét nghiệm", VdaOrder.PRIORITY_URGENT,
            "L2_WARD_WEST", 2, (14.00, -21.00),
            "L2_NURSE_STATION", 2, (20.00, -33.00),
            pref="amr_2",
        )
        time.sleep(0.5)
        node.send_estop("amr_2")

        reassigned_to = ""
        t_c = time.time()
        while time.time() - t_c < 25.0:
            oc = node._order(rc.order_id)
            if oc and oc.assigned_robot_id == "amr_1":
                reassigned_to = oc.assigned_robot_id
                break
            time.sleep(0.2)

        reassign_after = int(node.snap.reassigned_orders) if node.snap else 0
        report["test_c_failover_reassign"] = {
            "order_id": rc.order_id,
            "initial_robot": rc.assigned_robot_id,
            "reassigned_to": reassigned_to,
            "reassigned_count_delta": reassign_after - reassign_before,
            "passed": bool(
                rc.assigned_robot_id == "amr_2"
                and reassigned_to == "amr_1"
                and (reassign_after - reassign_before) >= 1
            ),
        }

        report["passed"] = bool(
            report["test_a_l2_nearest"]["passed"]
            and report["test_b_cross_floor_l1_to_l3"]["passed"]
            and report["test_c_failover_reassign"]["passed"]
        )
        os.makedirs(os.path.dirname(os.path.abspath(args.out_json)), exist_ok=True)
        with open(args.out_json, "w", encoding="utf-8") as f:
            json.dump(report, f, indent=2)
        print("STAGE5_FMS_RESULT:", json.dumps(report, indent=2), flush=True)
        return 0 if report["passed"] else 1
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        th.join(timeout=2.0)
        node.destroy_node()


if __name__ == "__main__":
    raise SystemExit(main())
