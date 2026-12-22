#!/usr/bin/env python3
"""Customize Open-RMF hotel raw world for Hospital AMR multi-floor SLAM/Nav/Safety scenarios."""

import argparse
import os
import xml.etree.ElementTree as ET


def _ensure_plugin(world: ET.Element, filename: str, name: str, inner_xml: str = "") -> None:
    for plugin in world.findall("plugin"):
        if plugin.attrib.get("name") == name or plugin.attrib.get("filename") == filename:
            return
    el = ET.fromstring(f'<plugin filename="{filename}" name="{name}">{inner_xml}</plugin>')
    world.insert(0, el)


def _ensure_plugin_after(
    world: ET.Element,
    anchor_filename: str,
    filename: str,
    name: str,
    inner_xml: str = "",
) -> None:
    for plugin in world.findall("plugin"):
        if plugin.attrib.get("name") == name or plugin.attrib.get("filename") == filename:
            return
    el = ET.fromstring(f'<plugin filename="{filename}" name="{name}">{inner_xml}</plugin>')
    children = list(world)
    for idx, child in enumerate(children):
        if child.tag == "plugin" and child.attrib.get("filename") == anchor_filename:
            world.insert(idx + 1, el)
            return
    world.insert(0, el)


def _make_static_box(
    model_name: str,
    x: float,
    y: float,
    z: float,
    sx: float,
    sy: float,
    sz: float,
    rgba: str,
    collision: bool = True,
    visibility_flags: int | None = None,
) -> ET.Element:
    vis_flag = f"<visibility_flags>{visibility_flags}</visibility_flags>" if visibility_flags is not None else ""
    col_xml = (
        f'<collision name="col"><geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry></collision>'
        if collision
        else ""
    )
    xml_str = f"""<model name="{model_name}">
  <static>true</static>
  <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>
  <link name="body">
    <visual name="vis">
      <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
      <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>
      {vis_flag}
    </visual>
    {col_xml}
  </link>
</model>"""
    return ET.fromstring(xml_str)


def _make_floor_signage(model_name: str, x: float, y: float, z_floor: float, rgba: str, num_bars: int) -> ET.Element:
    """Create overhead semantic floor placard (clear of robot height) facing Lift1 exit."""
    bars = []
    spacing = 0.24
    start_x = -0.5 * (num_bars - 1) * spacing
    for i in range(num_bars):
        bx = start_x + i * spacing
        bars.append(
            f'<visual name="bar_{i}"><pose>{bx:.3f} 0.05 1.45 0 0 0</pose>'
            f'<geometry><box><size>0.10 0.04 0.50</size></box></geometry>'
            f'<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material></visual>'
        )
    xml_str = f"""<model name="{model_name}">
  <static>true</static>
  <pose>{x:.4f} {y:.4f} {z_floor:.4f} 0 0 0</pose>
  <link name="sign_link">
    <visual name="header_band">
      <pose>0 0.05 1.90 0 0 0</pose>
      <geometry><box><size>1.80 0.06 0.28</size></box></geometry>
      <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>
    </visual>
    {''.join(bars)}
  </link>
</model>"""
    return ET.fromstring(xml_str)


def customize(raw_path: str, out_world: str, out_yaml: str) -> None:
    tree = ET.parse(raw_path)
    root = tree.getroot()
    world = root.find("world")
    if world is None:
        raise RuntimeError(f"No <world> element found in {raw_path}")

    # 1. Ensure required Gazebo Harmonic sensor & physics plugins
    _ensure_plugin(
        world,
        "gz-sim-sensors-system",
        "gz::sim::systems::Sensors",
        "<render_engine>ogre2</render_engine>",
    )
    _ensure_plugin(world, "gz-sim-imu-system", "gz::sim::systems::Imu")
    _ensure_plugin(world, "gz-sim-air-pressure-system", "gz::sim::systems::AirPressure")
    _ensure_plugin_after(world, "liblift.so", "libamr_lift_cmd_sanitizer.so", "amr_lift_cmd_sanitizer")

    # 2. Remove embedded RMF slotcar demo robots
    removed = []
    for inc in list(world.findall("include")):
        uri = inc.findtext("uri", "")
        name = inc.findtext("name", "")
        if uri.startswith("model://Open-RMF/") or any(
            k in name.lower() for k in ("cleanerbot", "tinybot", "deliverybot")
        ):
            world.remove(inc)
            removed.append(name)

    # 3. Inject glass trap (ENV-01), semi-static obstacles (ENV-02), and L2/L3 signage (ENV-03/MF-01)
    injections = [
        _make_static_box(
            "rmf_glass_trap",
            23.8,
            -32.0,
            1.0,
            6.0,
            0.06,
            2.0,
            "0.28 0.75 0.95 0.35",
            collision=True,
            visibility_flags=2,
        ),
        _make_static_box("semistatic_bed_1", 25.5, -29.5, 0.425, 2.0, 1.1, 0.85, "0.25 0.45 0.70 1.0"),
        _make_static_box("semistatic_cart_1", 27.5, -29.8, 0.45, 1.1, 0.8, 0.90, "0.55 0.58 0.62 1.0"),
        _make_static_box("semistatic_cart_2", 23.0, -34.2, 0.45, 1.1, 0.9, 0.90, "0.55 0.58 0.62 1.0"),
        _make_floor_signage("rmf_floor2_signage", 19.77, -22.8, 8.0, "0.05 0.65 0.75 1.0", 2),
        _make_floor_signage("rmf_floor3_signage", 19.77, -22.8, 16.0, "0.90 0.45 0.08 1.0", 3),
    ]
    for el in injections:
        world.append(el)

    ET.indent(tree, space="  ")
    os.makedirs(os.path.dirname(out_world), exist_ok=True)
    tree.write(out_world, encoding="utf-8", xml_declaration=True)

    layout_yaml = """world_name: "sim_world"
source_building: "open-rmf/rmf_demos (jazzy) hotel.building.yaml"

floors:
  L1:
    id: 1
    z_m: 0.0
    visual_theme: "lobby_furniture"
  L2:
    id: 2
    z_m: 8.0
    visual_theme: "teal_roman_ii"
  L3:
    id: 3
    z_m: 16.0
    visual_theme: "amber_roman_iii"

lifts:
  Lift1:
    center: [19.7665, -18.9313]
    doorway_south: [19.7665, -20.3313]
    spawn_in_front: [19.7665, -21.80, 0.12, 1.5708]
    floors: ["L1", "L2", "L3"]
  Lift2:
    center: [16.9825, -24.2209]
    doorway_north: [16.9825, -22.8209]
    floors: ["L1", "L2", "L3"]

scenarios:
  glass_trap:
    model_name: "rmf_glass_trap"
    pose: [23.8, -32.0, 1.0]
    size: [6.0, 0.06, 2.0]
    visibility_flags: 2
  semistatic_obstacles:
    - name: "semistatic_bed_1"
      pose: [25.5, -29.5, 0.425]
    - name: "semistatic_cart_1"
      pose: [27.5, -29.8, 0.45]
    - name: "semistatic_cart_2"
      pose: [23.0, -34.2, 0.45]
"""
    os.makedirs(os.path.dirname(out_yaml), exist_ok=True)
    with open(out_yaml, "w", encoding="utf-8") as f:
        f.write(layout_yaml)

    print(f"Removed demo robots: {removed}")
    print(f"Wrote {out_world} and {out_yaml}")


def main() -> None:
    pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    parser = argparse.ArgumentParser()
    parser.add_argument("--raw-world", default=os.path.join(pkg_dir, "worlds", "rmf_hotel_raw.world"))
    parser.add_argument("--out-world", default=os.path.join(pkg_dir, "worlds", "rmf_hotel.world"))
    parser.add_argument("--out-yaml", default=os.path.join(pkg_dir, "config", "rmf_hotel_layout.yaml"))
    args = parser.parse_args()
    customize(args.raw_world, args.out_world, args.out_yaml)


if __name__ == "__main__":
    main()
