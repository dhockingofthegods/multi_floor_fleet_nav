#!/usr/bin/env python3
"""Run 3-way ablation benchmark trials across Stage 1 scenarios inside ROS 2 container."""

import argparse
import csv
import json
import os
import signal
import subprocess
import sys
import time
import yaml


def _cleanup_sim(proc: subprocess.Popen | None) -> None:
    if proc is not None:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            proc.wait(timeout=6)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
    for pat in ("gz sim", "parameter_bridge", "bt_navigator", "controller_server", "planner_server", "amcl", "ekf_node"):
        subprocess.run(["pkill", "-9", "-f", pat], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(2.0)


def _run_one_trial(
    scenario_name: str,
    scenario: dict,
    mode: str,
    trial_idx: int,
    config_path: str,
    out_dir: str,
    domain_id: int,
) -> dict:
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = str(domain_id)
    env["GZ_PARTITION"] = f"bench_{scenario_name}_{mode}_{trial_idx}_{domain_id}"

    start = scenario["start"]
    launch_cmd = [
        "ros2", "launch",
        scenario["world_launch_pkg"],
        scenario["world_launch_file"],
        f"mode:={mode}",
        "headless:=true",
        "launch_foxglove:=false",
        f"map_yaml:={scenario['map_yaml']}",
        f"init_x:={start[0]}",
        f"init_y:={start[1]}",
        f"init_yaw:={start[2]}",
    ]
    if scenario["world_launch_file"] == "rmf_hotel_nav.launch.py":
        launch_cmd.append("launch_safety:=false")

    log_path = os.path.join(out_dir, f"{scenario_name}__{mode}__t{trial_idx}.launch.log")
    json_path = os.path.join(out_dir, f"{scenario_name}__{mode}__t{trial_idx}.json")

    print(f"\n=== Running [{scenario_name}] mode={mode} trial={trial_idx} (domain={domain_id}) ===", flush=True)
    with open(log_path, "w", encoding="utf-8") as log_f:
        sim_proc = subprocess.Popen(
            launch_cmd,
            env=env,
            stdout=log_f,
            stderr=subprocess.STDOUT,
            preexec_fn=os.setsid,
        )
        try:
            eval_cmd = [
                "ros2", "run", "amr_benchmarks", "scenario_evaluator.py",
                "--scenario", scenario_name,
                "--mode", mode,
                "--config", config_path,
                "--out-json", json_path,
            ]
            timeout_wall = float(scenario.get("timeout_s", 55.0)) * 2.0 + 75.0
            subprocess.run(eval_cmd, env=env, check=True, timeout=timeout_wall)
        finally:
            _cleanup_sim(sim_proc)

    with open(json_path, "r", encoding="utf-8") as f:
        res = json.load(f)
    res["trial"] = trial_idx
    return res


def _write_reports(rows: list[dict], out_dir: str) -> None:
    if not rows:
        return
    csv_path = os.path.join(out_dir, "stage1_benchmark_report.csv")
    md_path = os.path.join(out_dir, "stage1_benchmark_report.md")

    fields = [
        "scenario", "mode", "trial", "goal_reached", "glass_collision", "kpi_passed",
        "min_glass_clearance_m", "ape_rmse_m", "ape_max_m", "rpe_rmse_m",
        "rms_linear_jerk_mps3", "rms_angular_jerk_rps3", "oscillation_count",
        "mean_speed_mps", "deg_trigger_rate", "min_inlier_ratio",
        "elapsed_s", "path_length_m", "dist_to_goal_m", "status",
    ]
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for r in rows:
            writer.writerow({k: r.get(k, "") for k in fields})

    md_lines = [
        "# Stage 1B Benchmark Report (3-Way Ablation)",
        "",
        "| Scenario | Mode | Reached | Glass Collision | Min Clearance (m) | APE RMSE (m) | RPE RMSE (m) | RMS Jerk (m/s^3) | Oscillations | Deg Trigger Rate | Elapsed (s) | KPI Pass |",
        "| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
    ]
    for r in rows:
        md_lines.append(
            f"| {r['scenario']} | `{r['mode']}` | {'YES' if r['goal_reached'] else 'NO'} "
            f"| {'YES' if r['glass_collision'] else 'NO'} | {r['min_glass_clearance_m']:.3f} "
            f"| {r['ape_rmse_m']:.4f} | {r['rpe_rmse_m']:.4f} | {r['rms_linear_jerk_mps3']:.3f} "
            f"| {r['oscillation_count']} | {r['deg_trigger_rate']:.3f} | {r['elapsed_s']:.1f} "
            f"| {'PASS' if r['kpi_passed'] else 'FAIL'} |"
        )
    with open(md_path, "w", encoding="utf-8") as f:
        f.write("\n".join(md_lines) + "\n")

    print("\n" + "\n".join(md_lines), flush=True)


def main() -> int:
    try:
        from ament_index_python.packages import get_package_share_directory
        default_cfg = os.path.join(
            get_package_share_directory("amr_benchmarks"),
            "config",
            "stage1_scenarios.yaml",
        )
    except Exception:
        default_cfg = os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            "config",
            "stage1_scenarios.yaml",
        )
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default=default_cfg)
    parser.add_argument(
        "--scenarios",
        nargs="+",
        default=["S1_GLASS_TRAP", "S2_SEMISTATIC_CLUTTER", "S3_CORRIDOR_DEGENERACY"],
    )
    parser.add_argument(
        "--modes",
        nargs="+",
        default=["baseline", "baseline_range", "ours"],
    )
    parser.add_argument("--trials", type=int, default=1)
    parser.add_argument("--base-domain-id", type=int, default=71)
    parser.add_argument("--out-dir", default="/ws/src/amr_benchmarks/results")
    args = parser.parse_args()

    with open(args.config, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)

    os.makedirs(args.out_dir, exist_ok=True)
    rows = []
    domain_id = args.base_domain_id

    for sc_name in args.scenarios:
        if sc_name not in cfg["scenarios"]:
            raise KeyError(f"Unknown scenario '{sc_name}'")
        sc = cfg["scenarios"][sc_name]
        for mode in args.modes:
            for t_idx in range(1, args.trials + 1):
                res = _run_one_trial(sc_name, sc, mode, t_idx, args.config, args.out_dir, domain_id)
                rows.append(res)
                domain_id += 1
                _write_reports(rows, args.out_dir)

    return 0


if __name__ == "__main__":
    sys.exit(main())
