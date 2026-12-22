# amr_relocalization

Stage 2: 3-Gate Elevator Exit Verification & Multi-Floor Relocalization Server.

## Current Implementation
- **Gate 1 (`baro_altitude_node.py`)**: Hypsometric barometer + IMU vertical acceleration EMA altitude estimator.
- **Gate 2 (`vpr_engine.py`)**: Coarse-to-fine VPR baseline using a Spatial-Pyramid HSV/Lab/Sobel global descriptor and ORB/RANSAC local verification, with an optional drop-in `onnx_model_path` global backbone hook.
- **Gate 3 (`floor_verification_server.py`)**: 2D LiDAR scan-to-map inlier verification against static floor PGMs (`rmf_hotel_L1..L3`), returning the configured cabin pose prior with live TF yaw.

> **Roadmap**: `onnxruntime`, `faiss`, and `lightglue` (e.g., MegaLoc/LightGlue learned VPR) are **not** bundled in the default Docker image yet and remain optional future upgrades.
