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
│   ├── amr_description/       # Differential-drive AMR URDF/Xacro + 6 sensors + ros2_control
│   ├── amr_sim_world/         # [Stage 0/1] 3-floor hospital world & elevator simulation
│   ├── amr_localization/      # [Stage 1] EKF + slam_toolbox + degeneracy-aware wrapper
│   ├── amr_relocalization/    # [Stage 2] Shared ONNX MegaLoc + FAISS + LightGlue server
│   ├── amr_navigation/        # [Stage 1/2] Nav2 (Smac, MPPI, Route, STVL) + Custom BT nodes
│   ├── amr_fleet_coordinator/ # [Stage 3] Priority Reservation Server & Passing Bay yielding
│   ├── amr_safety_blackbox/   # [Stage 3] Intrinsic watchdog & rolling MCAP blackbox
│   └── amr_benchmarks/        # [Stage 3] Automated CI scenarios + evo trajectory eval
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

# 3. Run Stage 0 glass-wall & multi-sensor headless smoke test
make smoke-test

# 4. Run smoke test with Foxglove Bridge enabled (ws://localhost:8765)
make foxglove
```
