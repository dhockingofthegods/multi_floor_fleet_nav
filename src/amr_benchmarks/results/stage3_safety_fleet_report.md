# Stage 3 Verification Report — Safety Guardian, MCAP Blackbox & VDA 5050 Fleet Coordinator

## 1. Implemented C++17 Packages
- **`amr_safety_blackbox` (`src/amr_safety_blackbox/`)**:
  - `safety_guardian_node.cpp`: Autoware/Apollo-inspired CommandGate/Guardian evaluating EMA-smoothed intrinsic confidence (`scan_inlier_ratio`, `lidar_occlusion_ratio`, `nis_odom_loc`, `is_degenerate`), asserting priority-100 zero-twist E-Stop on `/{ns}/cmd_vel_estop` at 20 Hz on `CRITICAL_LOST`, auto-triggering `/{ns}/dump_blackbox`, and enforcing 2.0 s hysteresis hold before clearing MRM.
  - `mcap_blackbox_node.cpp`: `MultiThreadedExecutor` (4 threads) + `create_generic_subscription` bounded ring buffer (`30.0 s` / `64 MiB` cap) matching `SensorDataQoS` and Reliable topics, flushing standard `.mcap` bags via `rosbag2_cpp::Writer` (`storage_id="mcap"`) plus companion `incident_report.json`.
  - `fault_injector_node.cpp`: Serves `/{ns}/inject_fault` (`LIDAR_OCCLUSION`, `WHEEL_SLIP`, `POSE_JUMP` via real shifted `/initialpose`, and `CLEAR`) with timed auto-expiry.
- **`amr_fleet_coordinator` (`src/amr_fleet_coordinator/`)**:
  - `fleet_coordinator_node.cpp`: VDA 5050 `Base/Horizon` reservation & priority arbiter (`/fleet/request_passage`, `/{ns}/fleet_pose`, `/{ns}/fleet_directive`) with passing-bay selection (`BAY_A`, `BAY_B`), preemption (`PRIORITY_URGENT=10 > PRIORITY_NORMAL=1`), cleared-horizon pruning (`isOppositeApproaching`), and 5 Hz watchdog `RELEASE_HOLD`.
  - `fleet_corridor_demo.launch.py` & `corridor_fleet_agent.py`: Dual-AMR (`amr_1`, `amr_2`) Gazebo Harmonic narrow-corridor (`1.08 m` wide) setup driven strictly from onboard wheel odometry (`/{ns}/odom`).

## 2. Live Test Results

### Test 1: `S6_FAULT_MRM_BLACKBOX` (`stage3_s6_fault_mrm.json`)
- **Boot & Pre-fault Transit**: Booted cleanly in `NOMINAL (state=0, estop=false)` with 0 false triggers; Nav2 accelerated to `0.473 m/s`.
- **Phase A (`LIDAR_OCCLUSION`, `severity=0.75`, `duration=6.0s`)**:
  - Triggered `CRITICAL_LOST` (`fault_code="LIDAR_OCCLUSION"`), robot halted to `< 0.05 m/s` in **`0.351 s`**.
  - Rolling MCAP bag flushed cleanly: **`2,938,982 bytes`**, **`2,035` messages** across all 6 topics (`/amr_1/scan`: 184, `/amr_1/imu/data`: 918, `/amr_1/odometry/filtered`: 458, `/amr_1/localization_health`: 97, `/amr_1/safety_state`: 226, `/amr_1/cmd_vel`: 152), verified valid via `ros2 bag info`.
  - Auto-cleared fault & recovered via 2.0 s hysteresis (`recovered_to_nominal=true`).
- **Phase B (`POSE_JUMP`, `severity=2.5 m`, `duration=5.0s`)**:
  - Real AMCL `/initialpose` jump dropped `scan_inlier_ratio` (`min=0.561`) and spiked innovation, intrinsically triggering `CRITICAL_LOST` (`fault_code="POSE_JUMP"`).

### Test 2: `S7_NARROW_CORRIDOR_FLEET_DEADLOCK` (`stage3_s7_fleet_deadlock.json`)
- **Scenario**: Head-on encounter in `hospital_3floor.sdf` Floor 1 narrow corridor (`1.08 m` wide): `amr_1` (`priority=10`, West `-27.5` -> East `-4.5`) vs `amr_2` (`priority=1`, East `-8.5` -> West `-27.5`).
- **Arbitration & Yield**:
  - Coordinator preempted `amr_2` -> `YIELD_TO_BAY (BAY_A)`.
  - `amr_2` pulled cleanly into Passing Bay A (`amr2_max_bay_y_m = 1.171 m`).
  - `amr_1` passed safely (`x=-12.16 m`) -> coordinator issued `RELEASE_HOLD` (`CORRIDOR_CLEAR`).
- **Goal & Safety KPIs**:
  - `amr_1` reached East goal (`dist = 0.149 m`), `amr_2` reached West goal (`dist = 0.172 m`) in `69.7 s`.
  - **`min_inter_robot_center_dist_m = 1.171 m`** (0 collisions, 0 deadlocks, `passed = true`).
