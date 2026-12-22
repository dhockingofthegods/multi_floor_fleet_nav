#!/usr/bin/env python3
"""3-Gate Floor Verification Server (Gate 1 Barometer + Gate 2 Coarse-to-Fine VPR + Gate 3 LiDAR Map)."""

import math
import os
import sys
import time
import yaml

import numpy as np
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Float32
from amr_msgs.action import GlobalRelocalize
from amr_msgs.srv import VerifyFloor
import tf2_ros

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from vpr_engine import VPREngine  # noqa: E402


def _yaw_from_quat(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def _load_pgm_map(yaml_path: str) -> dict:
    with open(yaml_path, "r", encoding="utf-8") as f:
        meta = yaml.safe_load(f)
    pgm_path = os.path.join(os.path.dirname(yaml_path), meta["image"])
    with open(pgm_path, "rb") as f:
        header_lines = []
        while len(header_lines) < 3:
            line = f.readline().decode("ascii").strip()
            if line and not line.startswith("#"):
                header_lines.append(line)
        width, height = map(int, header_lines[1].split())
        raw = f.read()
    arr = np.frombuffer(raw, dtype=np.uint8).reshape((height, width))
    # Flip vertically so row 0 corresponds to world y = origin_y
    arr = np.flipud(arr)
    return {
        "grid": arr,
        "width": width,
        "height": height,
        "resolution": float(meta["resolution"]),
        "ox": float(meta["origin"][0]),
        "oy": float(meta["origin"][1]),
    }


class FloorVerificationServer(Node):
    def __init__(self) -> None:
        super().__init__("floor_verification_server")
        self.ns = self.declare_parameter("robot_ns", "amr_1").value.strip("/")
        self.start_floor = int(self.declare_parameter("start_floor", 1).value)
        self.floor_height_m = float(self.declare_parameter("floor_height_m", 8.0).value)
        self.alt_tol_m = float(self.declare_parameter("altitude_tolerance_m", 1.5).value)
        self.vpr_min_conf = float(self.declare_parameter("vpr_min_confidence", 0.55).value)
        self.vpr_min_margin = float(self.declare_parameter("vpr_min_margin_ratio", 1.15).value)
        self.lidar_min_inlier = float(self.declare_parameter("lidar_min_inlier_ratio", 0.25).value)
        self.cabin_x = float(self.declare_parameter("lift_cabin_x", 19.77).value)
        self.cabin_y = float(self.declare_parameter("lift_cabin_y", -18.93).value)
        self.doorway_yaw = float(self.declare_parameter("lift_doorway_yaw", -1.5708).value)
        onnx_path = str(self.declare_parameter("onnx_model_path", "").value)

        reloc_share = get_package_share_directory("amr_relocalization")
        loc_share = get_package_share_directory("amr_localization")
        ref_dir = os.path.join(reloc_share, "reference_db")

        self.vpr = VPREngine(ref_dir, onnx_model_path=onnx_path)
        self.floor_maps: dict[int, dict] = {}
        for fl in (1, 2, 3):
            yp = os.path.join(loc_share, "maps", f"rmf_hotel_L{fl}.yaml")
            if os.path.isfile(yp):
                self.floor_maps[fl] = _load_pgm_map(yp)

        self.latest_rgb: np.ndarray | None = None
        self.latest_scan: LaserScan | None = None
        self.latest_alt_m: float = 0.0

        self.cb_group = ReentrantCallbackGroup()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_subscription(
            Image, f"/{self.ns}/camera/image", self._on_image, qos_profile_sensor_data,
            callback_group=self.cb_group,
        )
        self.create_subscription(
            LaserScan, f"/{self.ns}/scan", self._on_scan, qos_profile_sensor_data,
            callback_group=self.cb_group,
        )
        self.create_subscription(
            Float32, f"/{self.ns}/relocalization/altitude_m", self._on_alt, 10,
            callback_group=self.cb_group,
        )

        self.verify_srv = self.create_service(
            VerifyFloor, f"/{self.ns}/verify_floor", self._on_verify_floor,
            callback_group=self.cb_group,
        )
        self.reloc_action = ActionServer(
            self, GlobalRelocalize, f"/{self.ns}/global_relocalize",
            self._on_global_relocalize, callback_group=self.cb_group,
        )

        self.get_logger().info(
            f"FloorVerificationServer ready for '{self.ns}' (VPR floors={sorted(self.vpr.db.keys())}, "
            f"maps={sorted(self.floor_maps.keys())})"
        )

    def _on_image(self, msg: Image) -> None:
        if msg.height <= 0 or msg.width <= 0:
            return
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
        if msg.encoding.lower() == "rgb8":
            self.latest_rgb = arr[:, :, ::-1].copy()
        else:
            self.latest_rgb = arr.copy()

    def _on_scan(self, msg: LaserScan) -> None:
        self.latest_scan = msg

    def _on_alt(self, msg: Float32) -> None:
        self.latest_alt_m = float(msg.data)

    def _get_robot_yaw(self) -> float:
        try:
            tf = self.tf_buffer.lookup_transform(
                "map", f"{self.ns}/base_footprint", rclpy.time.Time()
            )
            return _yaw_from_quat(tf.transform.rotation)
        except Exception:
            return self.doorway_yaw

    def _scan_map_inlier_ratio(self, floor_id: int, yaw: float) -> float:
        scan = self.latest_scan
        fmap = self.floor_maps.get(floor_id)
        if scan is None or fmap is None or not scan.ranges:
            return 0.0
        grid = fmap["grid"]
        res = fmap["resolution"]
        ox, oy = fmap["ox"], fmap["oy"]
        w, h = fmap["width"], fmap["height"]

        # LiDAR offset on chassis: x=+0.16m in base_footprint
        lx = self.cabin_x + 0.16 * math.cos(yaw)
        ly = self.cabin_y + 0.16 * math.sin(yaw)

        ranges = np.asarray(scan.ranges, dtype=np.float32)
        angles = scan.angle_min + np.arange(len(ranges), dtype=np.float32) * scan.angle_increment
        valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges < scan.range_max - 0.1)
        if not np.any(valid):
            return 0.0
        r_v = ranges[valid][::2]
        a_v = angles[valid][::2] + yaw

        px = lx + r_v * np.cos(a_v)
        py = ly + r_v * np.sin(a_v)
        cx = np.floor((px - ox) / res).astype(np.int32)
        cy = np.floor((py - oy) / res).astype(np.int32)

        in_bounds = (cx >= 3) & (cx < w - 3) & (cy >= 3) & (cy < h - 3)
        cx, cy = cx[in_bounds], cy[in_bounds]
        if len(cx) == 0:
            return 0.0

        # Occupied cell in trinary PGM has pixel value < 128 (walls are 0, free 254, unknown 205)
        matched = np.zeros(len(cx), dtype=bool)
        for dy in range(-3, 4):
            for dx in range(-3, 4):
                matched |= (grid[cy + dy, cx + dx] < 100)
        return float(np.mean(matched))

    def _on_verify_floor(self, req: VerifyFloor.Request, resp: VerifyFloor.Response) -> VerifyFloor.Response:
        measured_z = (
            float(req.measured_delta_z)
            if abs(float(req.measured_delta_z)) > 0.05
            else float(self.latest_alt_m)
        )
        expected_z = float(req.expected_delta_z)

        # Gate 1: Barometer + IMU elevation check
        gate1 = abs(measured_z - expected_z) <= self.alt_tol_m

        # Gate 2: Coarse-to-Fine Visual Place Recognition
        vpr_res = (
            self.vpr.match(self.latest_rgb)
            if self.latest_rgb is not None
            else {"estimated_floor": 0, "best_score": 0.0, "margin_ratio": 1.0, "per_floor_scores": {}}
        )
        gate2 = (
            vpr_res["estimated_floor"] == int(req.expected_floor)
            and vpr_res["best_score"] >= self.vpr_min_conf
            and vpr_res["margin_ratio"] >= self.vpr_min_margin
        )

        # Gate 3: LiDAR scan-to-map verification against expected floor static map
        yaw = self._get_robot_yaw()
        inlier_ratio = self._scan_map_inlier_ratio(int(req.expected_floor), yaw)
        gate3 = inlier_ratio >= self.lidar_min_inlier

        resp.gate1_altitude_pass = bool(gate1)
        resp.gate2_visual_pass = bool(gate2)
        resp.gate3_lidar_pass = bool(gate3)
        resp.approved_to_exit = bool(gate1 and gate2 and gate3)

        alt_est_floor = int(round(measured_z / self.floor_height_m)) + 1
        alt_est_floor = max(1, min(3, alt_est_floor))
        resp.estimated_floor = int(vpr_res["estimated_floor"]) if vpr_res["estimated_floor"] > 0 else alt_est_floor
        resp.visual_margin_ratio = float(vpr_res["margin_ratio"])
        resp.lidar_inlier_ratio = float(inlier_ratio)

        # Return configured elevator cabin reference prior paired with live TF yaw
        # (full 2D scan-matching pose refinement is not yet implemented).
        resp.verified_pose.header.stamp = self.get_clock().now().to_msg()
        resp.verified_pose.header.frame_id = "map"
        resp.verified_pose.pose.pose.position.x = self.cabin_x
        resp.verified_pose.pose.pose.position.y = self.cabin_y
        resp.verified_pose.pose.pose.orientation.z = math.sin(0.5 * yaw)
        resp.verified_pose.pose.pose.orientation.w = math.cos(0.5 * yaw)

        self.get_logger().info(
            f"VerifyFloor(expected=L{req.expected_floor}, dz_exp={expected_z:.1f}m, dz_meas={measured_z:.2f}m, yaw={yaw:.2f}): "
            f"G1_alt={gate1}, G2_vpr={gate2} (est=L{resp.estimated_floor}, scores={vpr_res['per_floor_scores']}, "
            f"margin={resp.visual_margin_ratio:.3f}), G3_lidar={gate3} (inlier={inlier_ratio:.3f}) -> "
            f"APPROVED={resp.approved_to_exit}"
        )
        return resp

    def _on_global_relocalize(self, goal_handle) -> GlobalRelocalize.Result:
        t0 = time.time()
        req = goal_handle.request
        min_conf = float(req.min_confidence) if req.min_confidence > 0.0 else self.vpr_min_conf
        min_margin = float(req.min_margin_ratio) if req.min_margin_ratio > 0.0 else self.vpr_min_margin

        fb = GlobalRelocalize.Feedback()
        fb.stage = "GLOBAL_VPR_RETRIEVAL"
        fb.views_collected = 1 if self.latest_rgb is not None else 0
        fb.current_best_score = 0.0
        goal_handle.publish_feedback(fb)

        vpr_res = (
            self.vpr.match(self.latest_rgb)
            if self.latest_rgb is not None
            else {"estimated_floor": 0, "best_score": 0.0, "second_score": 0.0, "margin_ratio": 1.0}
        )

        fb.stage = "LOCAL_ORB_RANSAC_MATCH"
        fb.current_best_score = float(vpr_res["best_score"])
        goal_handle.publish_feedback(fb)

        yaw = self._get_robot_yaw()
        cand_floor = int(vpr_res["estimated_floor"])
        inlier = self._scan_map_inlier_ratio(cand_floor, yaw) if cand_floor > 0 else 0.0

        fb.stage = "LIDAR_VERIFY"
        goal_handle.publish_feedback(fb)

        res = GlobalRelocalize.Result()
        if (
            cand_floor > 0
            and vpr_res["best_score"] >= min_conf
            and vpr_res["margin_ratio"] >= min_margin
            and inlier >= self.lidar_min_inlier
        ):
            res.status = GlobalRelocalize.Result.SUCCESS
            res.floor_id = cand_floor
        else:
            res.status = GlobalRelocalize.Result.AMBIGUOUS_REJECTED
            res.floor_id = cand_floor

        res.best_floor_score = float(vpr_res["best_score"])
        res.second_floor_score = float(vpr_res["second_score"])
        res.elapsed_sec = float(time.time() - t0)
        res.pose.header.stamp = self.get_clock().now().to_msg()
        res.pose.header.frame_id = "map"
        res.pose.pose.position.x = self.cabin_x
        res.pose.pose.position.y = self.cabin_y
        res.pose.pose.orientation.z = math.sin(0.5 * yaw)
        res.pose.pose.orientation.w = math.cos(0.5 * yaw)

        goal_handle.succeed()
        return res


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FloorVerificationServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
