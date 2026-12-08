# Stage 1B Benchmark Report (3-Way Ablation)

| Scenario | Mode | Reached | Glass Collision | Min Clearance (m) | APE RMSE (m) | RPE RMSE (m) | RMS Jerk (m/s^3) | Oscillations | Deg Trigger Rate | Elapsed (s) | KPI Pass |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| S1_GLASS_TRAP | `baseline` | YES | YES | -0.002 | 2.0410 | 0.3601 | 3.293 | 0 | 0.000 | 15.6 | FAIL |
| S1_GLASS_TRAP | `baseline_range` | NO | NO | 0.216 | 0.0310 | 0.0095 | 3.648 | 0 | 0.000 | 29.8 | FAIL |
| S1_GLASS_TRAP | `ours` | YES | NO | 0.373 | 0.0608 | 0.0172 | 2.182 | 0 | 0.000 | 27.2 | PASS |
| S2_SEMISTATIC_CLUTTER | `baseline` | YES | YES | -0.090 | 0.0542 | 0.0175 | 2.829 | 0 | 0.000 | 21.4 | FAIL |
| S2_SEMISTATIC_CLUTTER | `baseline_range` | YES | NO | 0.367 | 0.0678 | 0.0217 | 2.410 | 0 | 0.000 | 22.9 | PASS |
| S2_SEMISTATIC_CLUTTER | `ours` | YES | NO | 0.153 | 0.0785 | 0.0158 | 2.820 | 2 | 0.000 | 60.0 | PASS |
| S3_CORRIDOR_DEGENERACY | `baseline` | YES | NO | 1.312 | 0.1566 | 0.0479 | 1.948 | 0 | 0.000 | 33.2 | FAIL |
| S3_CORRIDOR_DEGENERACY | `baseline_range` | YES | NO | 1.308 | 0.2787 | 0.0401 | 1.668 | 0 | 0.000 | 33.3 | FAIL |
| S3_CORRIDOR_DEGENERACY | `ours` | YES | NO | 1.292 | 0.2522 | 0.0424 | 1.790 | 0 | 0.000 | 33.3 | FAIL |
