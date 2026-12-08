# Stage 2 Verification Report — Multi-Floor Elevator Relocalization & URDF Sensor Audit

## 1. URDF Sensor Mount Fixes (`amr.urdf.xacro`)
- **LiDAR (`lidar_joint`)**: Moved from `xyz="0.16 0.0 0.240"` to `xyz="0.16 0.0 0.300"` (`z_world = 0.385 m`) with pedestal link visual (`z=-0.08`, length `0.11 m`) so both 2D (`0°`) and 3D (`-15°`) beams clear the front camera and rear payload deck with 0 self-hits.
- **RGB-D Camera (`camera_joint`)**: Moved to `xyz="0.355 0.0 0.180"` (`z_world = 0.265 m`), `rpy="0 -0.10 0"` (pitched up `5.7°`), clear above chassis top (`z=0.160 m`), ahead of front bumper (`x=0.340 m`), and well below the LiDAR scan plane (`z=0.300 m`).
- **URDF Check**: `xacro | check_urdf -` passed cleanly for both `lidar_mode:=2d` and `lidar_mode:=3d`.

## 2. Live 3-Floor VPR Reference DB (`reference_db/L1.png`, `L2.png`, `L3.png`)
- Fixed wall occlusion of `rmf_floor2_signage` (Teal `II`) and `rmf_floor3_signage` (Amber `III`) in `src/amr_sim_world/worlds/rmf_hotel.world` (`y=-22.55 m`, high-contrast backing board + bars at `z_rel=1.15..1.62 m`).
- Fixed `uint8` overflow in `src/amr_relocalization/scripts/vpr_engine.py` Hue/Lab histogram binning and cropped identical doorway jambs (`x < 0.18*w`).
- Self/cross-floor discrimination on captured `320x240` images:
  - **Query L1**: `estimated_floor=1`, `best_score=1.0`, `second_score=0.6265`, **`margin_ratio=1.596`** (`per_floor={1: 1.0, 2: 0.1623, 3: 0.6265}`)
  - **Query L2**: `estimated_floor=2`, `best_score=1.0`, `second_score=0.4475`, **`margin_ratio=2.235`** (`per_floor={1: 0.2463, 2: 1.0, 3: 0.4475}`)
  - **Query L3**: `estimated_floor=3`, `best_score=1.0`, `second_score=0.6865`, **`margin_ratio=1.457`** (`per_floor={1: 0.6865, 2: 0.4475, 3: 1.0}`)

## 3. Live Multi-Floor Mission Results (`amr_navigation` + `amr_relocalization` + Open-RMF `Lift1`)

| Scenario | Start -> Target | Gate 1 (Baro+IMU Δz) | Gate 2 (VPR) | Gate 3 (LiDAR Inlier) | Approved / Blocked | Nav2 Goal on L3 (`15.50, -21.80`) | Elapsed |
|---|---|---|---|---|---|---|---|
| **S5_MULTIFLOOR_L1_TO_L3** | `L1 -> L3` | PASS (`16.000 m`) | PASS (`est=L3`, `margin=1.422`) | PASS (`0.768`) | `approved=True` | **REACHED** (`status=4`, `dist=0.296 m`, `z=16.0 m`) | `85.44 s` |
| **S5B (Step 1: Injected L2 Trap)** | `L1 -> L2` (exp `L3`) | **FAIL** (`8.005 m` vs `16.0 m`) | **FAIL** (`est=L2`, `margin=2.683`) | PASS (`0.700`, fooled by symmetry) | **`blocked=True`** (`inside_cabin=True`) | Held inside cabin (`y > -20.0`) | — |
| **S5B (Step 2: Recovery to L3)** | `L2 -> L3` | PASS (`16.022 m`) | PASS (`est=L3`, `margin=1.509`) | PASS (`0.701`) | **`recovered=True`** (`approved=True`) | **REACHED** (`status=4`, `dist=0.260 m`, `z=16.0 m`) | `102.61 s` |

## 4. Key Engineering Takeaways
1. **Why 3-Gate Verification Matters**: In `S5B_WRONG_FLOOR_TRAP`, Gate 3 (2D LiDAR scan-to-map) scored `0.700` on the wrong floor (`L2`) because L2 and L3 share identical shaft/corridor geometry (`L2` vs `L3` prior maps). Gate 1 (Barometer+IMU `8.005 m` vs `16.0 m`) and Gate 2 (VPR detecting Teal `II` with `margin=2.683`) both independently caught the wrong-floor drop and prevented the AMR from exiting into the wrong floor.
2. **Dynamic Floor Switching**: After `VerifyFloor` approved exit on `L3`, `elevator_mission_node.py` dynamically switched `map_server` via `/map_server/load_map` (`rmf_hotel_L3.yaml`), reset AMCL via `/initialpose`, cleared local/global costmaps, exited `Lift1`, and completed autonomous MPPI navigation to `(15.50, -21.80, z=16.0 m)` within `<= 0.30 m` error using only onboard EKF odometry (`ground_truth/odom` used strictly read-only for KPI reporting).
