#!/usr/bin/env python3
"""Generate clean 2D occupancy grid maps (.pgm + .yaml) for L1/L2/L3 of Open-RMF hotel
and Floor 1 of the lightweight hospital world.

Unmapped dynamic/transparent traps (glass walls and semi-static beds/carts) are
intentionally omitted from the static prior map so live perception and Nav2
plugins are tested against real unmapped hazards.
"""

import argparse
import math
import os
import yaml


def _point_in_polygon(px: float, py: float, poly: list[tuple[float, float]]) -> bool:
    inside = False
    n = len(poly)
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if ((yi > py) != (yj > py)) and (
            px < (xj - xi) * (py - yi) / ((yj - yi) if abs(yj - yi) > 1e-12 else 1e-12) + xi
        ):
            inside = not inside
        j = i
    return inside


def _dist_point_to_segment(px: float, py: float, x1: float, y1: float, x2: float, y2: float) -> float:
    dx = x2 - x1
    dy = y2 - y1
    len_sq = dx * dx + dy * dy
    if len_sq <= 1e-12:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / len_sq))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def _compute_level_transforms(building: dict) -> dict[str, tuple[float, float, float, float]]:
    """Return {level_name: (scale, rot, tx, ty)} matching rmf_building_map_tools Transform."""
    levels = building["levels"]
    ref_name = "L1" if "L1" in levels else next(iter(levels))
    ref_lv = levels[ref_name]
    ref_verts = ref_lv["vertices"]
    i1, i2, props = ref_lv["measurements"][0]
    ref_dist_px = math.hypot(
        ref_verts[i2][0] - ref_verts[i1][0], ref_verts[i2][1] - ref_verts[i1][1]
    )
    ref_scale = float(props["distance"][1]) / ref_dist_px
    ref_fids = {f[2]: (float(f[0]), float(f[1])) for f in ref_lv.get("fiducials", [])}

    transforms: dict[str, tuple[float, float, float, float]] = {}
    for lvl_name, lv in levels.items():
        if lvl_name == ref_name or not lv.get("fiducials"):
            transforms[lvl_name] = (ref_scale, 0.0, 0.0, 0.0)
            continue
        lvl_fids = {f[2]: (float(f[0]), float(f[1])) for f in lv["fiducials"]}
        common = [k for k in ref_fids if k in lvl_fids]
        if len(common) < 2:
            transforms[lvl_name] = (ref_scale, 0.0, 0.0, 0.0)
            continue
        pairs = [(ref_fids[k], lvl_fids[k]) for k in common]
        bearings = []
        distances = []
        for a in range(len(pairs)):
            for b in range(a + 1, len(pairs)):
                r0, l0 = pairs[a]
                r1, l1 = pairs[b]
                # BuildingTransform bearing uses flipped y = -(v.y)
                b_ref = math.atan2(-(r1[1] - r0[1]), r1[0] - r0[0])
                b_lvl = math.atan2(-(l1[1] - l0[1]), l1[0] - l0[0])
                bearings.append((b_ref, b_lvl))
                d_ref = math.hypot(r1[0] - r0[0], r1[1] - r0[1])
                d_lvl = math.hypot(l1[0] - l0[0], l1[1] - l0[1])
                distances.append((d_ref, d_lvl))

        s_sin = sum(math.sin(bl - br) for br, bl in bearings)
        s_cos = sum(math.cos(bl - br) for br, bl in bearings)
        rot = -math.atan2(s_sin, s_cos)
        rel_scale = sum(dl / dr for dr, dl in distances) / len(distances)
        scale = ref_scale / rel_scale

        cr, sr = math.cos(rot), math.sin(rot)
        tx_sum = 0.0
        ty_sum = 0.0
        for r_pt, l_pt in pairs:
            lx = l_pt[0] / rel_scale
            ly = l_pt[1] / rel_scale
            rx = cr * lx - sr * ly
            ry = sr * lx + cr * ly
            tx_sum += rx - r_pt[0]
            ty_sum += ry - r_pt[1]
        tx = -ref_scale * tx_sum / len(pairs)
        ty = -ref_scale * ty_sum / len(pairs)
        transforms[lvl_name] = (scale, rot, tx, ty)
    return transforms


def _transform_point_world(px: float, py: float, tf_tuple: tuple[float, float, float, float]) -> tuple[float, float]:
    scale, rot, tx, ty = tf_tuple
    cr, sr = math.cos(rot), math.sin(rot)
    wx = (cr * px - sr * py) * scale + tx
    wy = (sr * px + cr * py) * scale + ty
    # Gazebo world y is negated relative to RMF image y
    return (wx, -wy)


def _write_pgm_and_yaml(
    out_dir: str,
    prefix: str,
    grid: bytearray,
    width: int,
    height: int,
    resolution: float,
    origin_x: float,
    origin_y: float,
) -> None:
    os.makedirs(out_dir, exist_ok=True)
    pgm_name = f"{prefix}.pgm"
    pgm_path = os.path.join(out_dir, pgm_name)
    yaml_path = os.path.join(out_dir, f"{prefix}.yaml")

    with open(pgm_path, "wb") as f:
        header = f"P5\n{width} {height}\n255\n".encode("ascii")
        f.write(header)
        # PGM row 0 is top of image (max y in ROS map frame)
        for row in range(height - 1, -1, -1):
            start = row * width
            f.write(grid[start : start + width])

    map_meta = {
        "image": pgm_name,
        "mode": "trinary",
        "resolution": resolution,
        "origin": [round(origin_x, 4), round(origin_y, 4), 0.0],
        "negate": 0,
        "occupied_thresh": 0.65,
        "free_thresh": 0.25,
    }
    with open(yaml_path, "w", encoding="utf-8") as f:
        yaml.safe_dump(map_meta, f, sort_keys=False)

    free_cnt = grid.count(254)
    occ_cnt = grid.count(0)
    print(f"Wrote {pgm_path} ({width}x{height} @ {resolution}m/px, free={free_cnt}, occ={occ_cnt})")


def _rasterize_segments(
    grid: bytearray,
    width: int,
    height: int,
    resolution: float,
    origin_x: float,
    origin_y: float,
    segments: list[tuple[float, float, float, float]],
    half_thickness: float,
    val: int,
) -> None:
    for x1, y1, x2, y2 in segments:
        min_col = max(0, int(math.floor((min(x1, x2) - half_thickness - origin_x) / resolution)) - 1)
        max_col = min(width - 1, int(math.ceil((max(x1, x2) + half_thickness - origin_x) / resolution)) + 1)
        min_row = max(0, int(math.floor((min(y1, y2) - half_thickness - origin_y) / resolution)) - 1)
        max_row = min(height - 1, int(math.ceil((max(y1, y2) + half_thickness - origin_y) / resolution)) + 1)
        for r in range(min_row, max_row + 1):
            wy = origin_y + (r + 0.5) * resolution
            row_off = r * width
            for c in range(min_col, max_col + 1):
                wx = origin_x + (c + 0.5) * resolution
                if _dist_point_to_segment(wx, wy, x1, y1, x2, y2) <= half_thickness:
                    grid[row_off + c] = val


def generate_rmf_hotel_maps(building_yaml: str, out_dir: str, resolution: float = 0.05) -> None:
    with open(building_yaml, "r", encoding="utf-8") as f:
        building = yaml.safe_load(f)

    transforms = _compute_level_transforms(building)
    ref_tf = transforms["L1"]

    # Build lift shaft outer walls (omitting doorway sides so robot can enter lifts)
    lifts = building.get("lifts", {})
    lift_shafts = []
    for lift_name, linfo in lifts.items():
        lx, ly = _transform_point_world(float(linfo["x"]), float(linfo["y"]), ref_tf)
        half_w = 0.5 * float(linfo.get("width", 2.7))
        half_d = 0.5 * float(linfo.get("depth", 2.7))
        doors = linfo.get("doors", {})
        door_ys = [float(d.get("y", 0.0)) for d in doors.values()]
        # Outer 4 walls of shaft; open the side with a door
        segs = [
            (lx - half_w, ly - half_d, lx - half_w, ly + half_d),
            (lx + half_w, ly - half_d, lx + half_w, ly + half_d),
        ]
        if not any(dy < -0.5 for dy in door_ys):
            segs.append((lx - half_w, ly - half_d, lx + half_w, ly - half_d))
        if not any(dy > 0.5 for dy in door_ys):
            segs.append((lx - half_w, ly + half_d, lx + half_w, ly + half_d))
        lift_shafts.append((lift_name, lx, ly, half_w, half_d, segs))

    for lvl_name in ("L1", "L2", "L3"):
        lv = building["levels"][lvl_name]
        tf_tup = transforms[lvl_name]
        verts_world = [
            _transform_point_world(float(v[0]), float(v[1]), tf_tup)
            for v in lv["vertices"]
        ]

        floor_polys = []
        for fl in lv.get("floors", []):
            poly = [verts_world[idx] for idx in fl["vertices"]]
            floor_polys.append(poly)

        wall_segs = []
        for w in lv.get("walls", []):
            v1 = verts_world[int(w[0])]
            v2 = verts_world[int(w[1])]
            wall_segs.append((v1[0], v1[1], v2[0], v2[1]))

        all_pts = [pt for poly in floor_polys for pt in poly] + [
            (s[0], s[1]) for s in wall_segs
        ] + [(s[2], s[3]) for s in wall_segs]
        min_x = min(p[0] for p in all_pts) - 2.0
        max_x = max(p[0] for p in all_pts) + 2.0
        min_y = min(p[1] for p in all_pts) - 2.0
        max_y = max(p[1] for p in all_pts) + 2.0

        width = int(math.ceil((max_x - min_x) / resolution))
        height = int(math.ceil((max_y - min_y) / resolution))
        grid = bytearray([205]) * (width * height)

        # Fill floor polygons with free space (254)
        for poly in floor_polys:
            p_min_x = min(p[0] for p in poly)
            p_max_x = max(p[0] for p in poly)
            p_min_y = min(p[1] for p in poly)
            p_max_y = max(p[1] for p in poly)
            c0 = max(0, int(math.floor((p_min_x - min_x) / resolution)))
            c1 = min(width - 1, int(math.ceil((p_max_x - min_x) / resolution)))
            r0 = max(0, int(math.floor((p_min_y - min_y) / resolution)))
            r1 = min(height - 1, int(math.ceil((p_max_y - min_y) / resolution)))
            for r in range(r0, r1 + 1):
                wy = min_y + (r + 0.5) * resolution
                row_off = r * width
                for c in range(c0, c1 + 1):
                    wx = min_x + (c + 0.5) * resolution
                    if _point_in_polygon(wx, wy, poly):
                        grid[row_off + c] = 254

        # Mark lift interiors as free space so robot can plan inside
        for _, lx, ly, hw, hd, segs in lift_shafts:
            c0 = max(0, int(math.floor((lx - hw - min_x) / resolution)))
            c1 = min(width - 1, int(math.ceil((lx + hw - min_x) / resolution)))
            r0 = max(0, int(math.floor((ly - hd - min_y) / resolution)))
            r1 = min(height - 1, int(math.ceil((ly + hd - min_y) / resolution)))
            for r in range(r0, r1 + 1):
                row_off = r * width
                for c in range(c0, c1 + 1):
                    grid[row_off + c] = 254

        # Rasterize static walls & lift shaft side walls (0.18m total thickness -> 0.09m half)
        _rasterize_segments(grid, width, height, resolution, min_x, min_y, wall_segs, 0.09, 0)
        for _, _, _, _, _, segs in lift_shafts:
            _rasterize_segments(grid, width, height, resolution, min_x, min_y, segs, 0.08, 0)

        _write_pgm_and_yaml(
            out_dir, f"rmf_hotel_{lvl_name}", grid, width, height, resolution, min_x, min_y
        )


def generate_hospital_floor1_map(out_dir: str, resolution: float = 0.05) -> None:
    """Generate clean Floor 1 map for procedural hospital_3floor.sdf (no glass/semistatic)."""
    min_x, max_x = -33.0, 68.0
    min_y, max_y = -13.0, 10.5
    width = int(math.ceil((max_x - min_x) / resolution))
    height = int(math.ceil((max_y - min_y) / resolution))
    grid = bytearray([205]) * (width * height)

    # Known free rectangular halls/corridors for procedural hospital Floor 1
    free_rects = [
        (-6.0, -5.0, 6.0, 5.5),       # central lobby
        (5.5, -1.8, 66.0, 1.8),       # 60m corridor
        (5.5, -9.6, 36.0, -7.2),      # semistatic wing
        (5.5, -8.5, 8.5, 1.8),        # connector to semistatic wing
        (-31.5, -0.62, -5.5, 0.62),   # single lane west
        (-16.0, 0.6, -12.0, 2.0),     # passing bay A
        (-26.0, -2.0, -22.0, -0.6),   # passing bay B
        (-31.8, -11.5, -29.4, 0.62),  # blind L south branch
    ]
    for rx0, ry0, rx1, ry1 in free_rects:
        c0 = max(0, int(math.floor((rx0 - min_x) / resolution)))
        c1 = min(width - 1, int(math.ceil((rx1 - min_x) / resolution)))
        r0 = max(0, int(math.floor((ry0 - min_y) / resolution)))
        r1 = min(height - 1, int(math.ceil((ry1 - min_y) / resolution)))
        for r in range(r0, r1 + 1):
            row_off = r * width
            for c in range(c0, c1 + 1):
                grid[row_off + c] = 254

    # Structural walls (glass section corridor y=1.8 in [25, 40] left unmapped intentionally)
    wall_segs = [
        (-6.0, -5.0, 6.0, -5.0),
        (-6.0, 5.5, 6.0, 5.5),
        (6.0, 1.8, 25.0, 1.8),
        (40.0, 1.8, 66.0, 1.8),
        (6.0, -1.8, 66.0, -1.8),
        (66.0, -1.8, 66.0, 1.8),
        (5.5, -9.6, 36.0, -9.6),
        (8.5, -7.2, 36.0, -7.2),
        (36.0, -9.6, 36.0, -7.2),
    ]
    _rasterize_segments(grid, width, height, resolution, min_x, min_y, wall_segs, 0.10, 0)
    _write_pgm_and_yaml(out_dir, "hospital_L1", grid, width, height, resolution, min_x, min_y)


def main() -> None:
    script_dir = os.path.dirname(os.path.abspath(__file__))
    pkg_dir = os.path.dirname(script_dir)
    ws_src = os.path.dirname(pkg_dir)
    default_building = os.path.join(
        ws_src, "amr_sim_world", "rmf_maps", "hotel", "hotel.building.yaml"
    )
    default_out = os.path.join(pkg_dir, "maps")

    parser = argparse.ArgumentParser()
    parser.add_argument("--building-yaml", default=default_building)
    parser.add_argument("--out-dir", default=default_out)
    parser.add_argument("--resolution", type=float, default=0.05)
    args = parser.parse_args()

    generate_rmf_hotel_maps(args.building_yaml, args.out_dir, args.resolution)
    generate_hospital_floor1_map(args.out_dir, args.resolution)


if __name__ == "__main__":
    main()
