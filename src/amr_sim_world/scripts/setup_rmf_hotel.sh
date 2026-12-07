#!/usr/bin/env bash
set -euo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
FUEL_DIR="${GZ_FUEL_CACHE:-/root/.gz/fuel}"

echo "[1/3] Generating RMF hotel building meshes and raw world..."
ros2 run rmf_building_map_tools building_map_generator gazebo \
  "${PKG_DIR}/rmf_maps/hotel/hotel.building.yaml" \
  "${PKG_DIR}/worlds/rmf_hotel_raw.world" \
  "${PKG_DIR}/worlds/rmf_hotel_models"

echo "[2/3] Downloading required OpenRobotics Fuel models into ${FUEL_DIR}..."
python3 - << PYEOF
import os, subprocess, urllib.parse, yaml

with open("${PKG_DIR}/rmf_maps/hotel/hotel.building.yaml") as f:
    b = yaml.safe_load(f)

models = sorted({m["model_name"] for lvl in b["levels"].values() for m in lvl.get("models", [])})
models_link_dir = os.path.join("${FUEL_DIR}", "models")
os.makedirs(models_link_dir, exist_ok=True)

for m in models:
    owner, name = m.split("/", 1)
    encoded_lower = urllib.parse.quote(name.lower())
    candidates = [
        os.path.join("${FUEL_DIR}", "fuel.gazebosim.org", owner.lower(), "models", name.lower()),
        os.path.join("${FUEL_DIR}", "fuel.gazebosim.org", owner.lower(), "models", encoded_lower),
    ]
    model_dir = next((d for d in candidates if os.path.isdir(d)), None)
    if model_dir is None:
        url = f"https://fuel.gazebosim.org/1.0/{owner}/models/{urllib.parse.quote(name)}"
        print(f"Downloading {m}...", flush=True)
        subprocess.run(["gz", "fuel", "download", "-u", url], check=True)
        model_dir = next((d for d in candidates if os.path.isdir(d)), None)
    if model_dir:
        vers = sorted([d for d in os.listdir(model_dir) if d.isdigit()], key=int)
        if vers:
            rel_target = os.path.relpath(os.path.join(model_dir, vers[-1]), models_link_dir)
            link = os.path.join(models_link_dir, name)
            if os.path.islink(link) or os.path.exists(link):
                os.unlink(link)
            os.symlink(rel_target, link)
PYEOF

echo "[3/3] Customizing rmf_hotel.world for Hospital AMR scenarios..."
python3 "${PKG_DIR}/scripts/customize_rmf_hotel.py" \
  --raw-world "${PKG_DIR}/worlds/rmf_hotel_raw.world" \
  --out-world "${PKG_DIR}/worlds/rmf_hotel.world" \
  --out-yaml "${PKG_DIR}/config/rmf_hotel_layout.yaml"

echo "Done! Ready to run: ros2 launch amr_sim_world rmf_hotel.launch.py"
