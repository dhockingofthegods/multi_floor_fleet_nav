# Hospital AMR Fleet — Multi-Floor SLAM, Navigation & Safety Portfolio

[![CI](https://github.com/dhockingofthegods/multi_floor_fleet_nav/actions/workflows/ci.yml/badge.svg)](https://github.com/dhockingofthegods/multi_floor_fleet_nav/actions/workflows/ci.yml)

Production-grade ROS 2 Jazzy + Gazebo Harmonic multi-robot AMR stack built for a 3-floor hospital environment, covering:
- **Degeneracy-Aware Fusion & Glass Trap Mitigation (`ENV-01`, `ENV-02`)**
- **DL Multi-Floor Global Relocalization & 3-Gate Elevator Exit (`ENV-03`, `MF-01`)**
- **Priority Corridor Reservation & Deadlock-Free Yielding (`FLT-01`)**
- **Intrinsic Localization Watchdog & Rolling MCAP Blackbox (`FLT-03`)**

## Workspace Layout

```text
hospital_amr_fleet/
├── docker/                    # ROS 2 Jazzy + Gazebo Harmonic GPU-ready container
├── src/
│   ├── amr_msgs/              # Custom ROS 2 msgs, srvs, and actions
│   ├── amr_description/       # Differential-drive AMR URDF/Xacro + 2D/3D LiDAR + 6 sensors
│   ├── amr_sim_world/         # 3-floor worlds (lightweight hospital & Open-RMF hotel + Fuel)
│   ├── amr_localization/      # [Stage 1] EKF + AMCL + glass fusion + PCA degeneracy monitor
│   ├── amr_relocalization/    # [Stage 2] 3-Gate verifier (Baro + Pyramid/ORB VPR + LiDAR; ONNX hook)
│   ├── amr_navigation/        # [Stage 1/2] Nav2 (SmacHybrid, MPPI) + GlassLayer & 2 MPPI critics
│   ├── amr_fleet_coordinator/ # [Stage 3] Priority Reservation Server & Passing Bay yielding
│   ├── amr_safety_blackbox/   # [Stage 3] Intrinsic watchdog & rolling MCAP blackbox
│   ├── amr_hunav_bridge/      # [Stage 4] HuNavSim 2.0 BT+SFM crowd bridge & evaluator
│   └── amr_benchmarks/        # [Stage 3/4] Automated CI scenarios + social KPI eval
├── Makefile
└── README.md
```

## Quickstart (GPU Docker)

```bash
# 1. Build lean ROS 2 Jazzy + Gazebo Harmonic image
#    (Use `make docker-build-vn` for fast Vietnam/Asia apt mirrors)
make docker-build

# 2. Build ROS 2 workspace inside container
make build

# 3. Run Stage 0 glass-wall & multi-sensor test (headless or 3D GUI + Foxglove)
make smoke-test
make smoke-gui

# 4. Run 3-floor worlds (lightweight hospital OR Open-RMF hotel with Fuel assets)
make hospital-foxglove
make hospital-gui
make setup-rmf-hotel       # One-time generate RMF meshes & cache 27 Fuel models (~49 MB)
make rmf-hotel-foxglove    # Headless Open-RMF 3-floor hotel + Foxglove Bridge (ws://localhost:8765)
make rmf-hotel-gui         # 3D Gazebo Harmonic GUI + Foxglove Bridge (ws://localhost:8765)

# 5. Run Stage 1–3 autonomous stack & verification suites
make rmf-nav               # Headless Nav2 + Safety Guardian + MCAP Blackbox
make rmf-nav-gui           # 3D Gazebo Harmonic GUI + Nav2 + Foxglove
make benchmark-stage1      # Run 3-way ablation benchmark (baseline vs baseline_range vs ours)
make rmf-multifloor-demo   # Launch 3D GUI + Nav2 + Stage 2 3-Gate Floor Verification
make stage3-safety-test    # Run Stage 3 S6 Fault MRM E-Stop & MCAP Blackbox test
make stage3-fleet-test     # Run Stage 3 S7 Dual-Robot VDA 5050 Passing Bay deadlock test
make fleet-demo-gui        # Launch 3D Gazebo GUI with 2-robot narrow corridor demo
make rmf-hunav-gui         # Launch 3D Gazebo GUI + Nav2 + HuNavSim 2.0 5-pedestrian crowd
make stage4-hunav-test     # Run Stage 4 HuNavSim 2.0 automated crowd & LiDAR check
# Optional: switch 2D LiDAR (default) to 16-beam 3D LiDAR:
# LIDAR_MODE=3d make rmf-nav-gui
```
