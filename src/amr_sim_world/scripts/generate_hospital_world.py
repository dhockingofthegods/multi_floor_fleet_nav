#!/usr/bin/env python3
"""Procedural generator for the 3-floor Hospital Gazebo Harmonic SDF world and layout metadata."""

import argparse
import os
from typing import List, Tuple

WALL_H = 2.8
WALL_T = 0.16
SLAB_T = 0.20

COLORS = {
    "wall": "0.86 0.88 0.90 1.0",
    "floor_1": "0.78 0.80 0.82 1.0",
    "floor_2": "0.76 0.81 0.83 1.0",
    "floor_3": "0.82 0.80 0.77 1.0",
    "glass": "0.28 0.75 0.95 0.35",
    "teal": "0.05 0.65 0.75 1.0",
    "amber": "0.90 0.45 0.08 1.0",
    "bed": "0.25 0.45 0.70 1.0",
    "cart": "0.55 0.58 0.62 1.0",
    "bay": "0.18 0.68 0.45 0.6",
    "cabin": "0.35 0.38 0.42 1.0",
    "cabin_floor": "0.28 0.30 0.34 1.0",
    "door": "0.60 0.66 0.72 0.92",
}


def _box_link(
    name: str,
    cx: float,
    cy: float,
    cz: float,
    sx: float,
    sy: float,
    sz: float,
    color: str,
    collision: bool = True,
    visibility_flags: int | None = None,
) -> str:
    vis_flag_xml = (
        f"        <visibility_flags>{visibility_flags}</visibility_flags>\n"
        if visibility_flags is not None
        else ""
    )
    col_xml = (
        f"""      <collision name="{name}_col">
        <pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0</pose>
        <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
      </collision>
"""
        if collision
        else ""
    )
    return f"""      <visual name="{name}_vis">
        <pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0</pose>
        <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
        <material>
          <ambient>{color}</ambient>
          <diffuse>{color}</diffuse>
        </material>
{vis_flag_xml}      </visual>
{col_xml}"""


def _wall_seg(
    name: str,
    x1: float,
    y1: float,
    x2: float,
    y2: float,
    z_base: float,
    thickness: float = WALL_T,
    height: float = WALL_H,
    color: str = COLORS["wall"],
    visibility_flags: int | None = None,
) -> str:
    dx = abs(x2 - x1)
    dy = abs(y2 - y1)
    cx = 0.5 * (x1 + x2)
    cy = 0.5 * (y1 + y2)
    cz = z_base + 0.5 * height
    if dx >= dy:
        sx, sy = dx + thickness, thickness
    else:
        sx, sy = thickness, dy + thickness
    return _box_link(name, cx, cy, cz, sx, sy, height, color, True, visibility_flags)


def _floor_slab(name: str, x1: float, x2: float, y1: float, y2: float, z_top: float, color: str) -> str:
    return _box_link(
        name,
        0.5 * (x1 + x2),
        0.5 * (y1 + y2),
        z_top - 0.5 * SLAB_T,
        x2 - x1,
        y2 - y1,
        SLAB_T,
        color,
        collision=True,
    )


def _static_model(model_name: str, links_xml: str) -> str:
    return f"""    <model name="{model_name}">
      <static>true</static>
      <link name="structure_link">
{links_xml}      </link>
    </model>
"""


def _obstacle_model(model_name: str, cx: float, cy: float, cz: float, sx: float, sy: float, sz: float, color: str) -> str:
    return f"""    <model name="{model_name}">
      <static>true</static>
      <pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0</pose>
      <link name="body">
        <visual name="vis">
          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
          <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
        </visual>
        <collision name="col">
          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
        </collision>
      </link>
    </model>
"""


def _build_floor1() -> str:
    z0 = 0.0
    parts: List[str] = []

    # Main Lobby [-6..6, -10..6.10] (lobby north wall centered at y=6.0, slab reaches y=6.10)
    # 60 m East Corridor [6..66, -1.8..1.8] + Turnaround [66..72, -4..4]
    # Semi-Static Wing [6..36, -9.6..-7.2]
    # Narrow Fleet Wing [-30..-6, -0.62..0.62] + Bays + Blind L-Turn [-31.24..-30, -12..0.62]
    # Lobby walls:
    parts.append(_wall_seg("f1_lobby_n_w", -6.0, 6.0, -1.0, 6.0, z0))
    parts.append(_wall_seg("f1_lobby_n_e", 1.0, 6.0, 6.0, 6.0, z0))
    parts.append(_wall_seg("f1_lobby_s", -6.0, -10.0, 6.0, -10.0, z0))
    parts.append(_wall_seg("f1_lobby_e_n", 6.0, 1.8, 6.0, 6.0, z0))
    parts.append(_wall_seg("f1_lobby_e_m", 6.0, -7.2, 6.0, -1.8, z0))
    parts.append(_wall_seg("f1_lobby_e_s", 6.0, -10.0, 6.0, -9.6, z0))
    parts.append(_wall_seg("f1_lobby_w_n", -6.0, 0.62, -6.0, 6.0, z0))
    parts.append(_wall_seg("f1_lobby_w_s", -6.0, -10.0, -6.0, -0.62, z0))

    # 60 m Long Corridor (ENV-01) [6..66, -1.8..1.8]
    parts.append(_wall_seg("f1_corr60_s", 6.0, -1.8, 66.0, -1.8, z0))
    parts.append(_wall_seg("f1_corr60_n1", 6.0, 1.8, 25.0, 1.8, z0))
    # 15 m Glass Wall [25..40] at y=1.8 (visibility_flags=2: LiDAR passes, Ultrasonic detects)
    parts.append(_wall_seg("f1_glass_15m", 25.0, 1.8, 40.0, 1.8, z0, thickness=0.06, color=COLORS["glass"], visibility_flags=2))
    parts.append(_wall_seg("f1_corr60_n2", 40.0, 1.8, 66.0, 1.8, z0))
    # Atrium outer wall behind glass at y=6.5 so LiDAR sees real geometry behind glass
    parts.append(_wall_seg("f1_atrium_n", 24.0, 6.5, 41.0, 6.5, z0))
    parts.append(_wall_seg("f1_atrium_w", 24.0, 1.8, 24.0, 6.5, z0))
    parts.append(_wall_seg("f1_atrium_e", 41.0, 1.8, 41.0, 6.5, z0))
    # Turnaround room [66..72, -4..4]
    parts.append(_wall_seg("f1_turn_n_entry", 66.0, 1.8, 66.0, 4.0, z0))
    parts.append(_wall_seg("f1_turn_s_entry", 66.0, -4.0, 66.0, -1.8, z0))
    parts.append(_wall_seg("f1_turn_n", 66.0, 4.0, 72.0, 4.0, z0))
    parts.append(_wall_seg("f1_turn_s", 66.0, -4.0, 72.0, -4.0, z0))
    parts.append(_wall_seg("f1_turn_e", 72.0, -4.0, 72.0, 4.0, z0))

    # Semi-Static Wing (ENV-02) [6..36, -9.6..-7.2]
    parts.append(_wall_seg("f1_semi_n", 6.0, -7.2, 36.0, -7.2, z0))
    parts.append(_wall_seg("f1_semi_s", 6.0, -9.6, 36.0, -9.6, z0))
    parts.append(_wall_seg("f1_semi_e", 36.0, -9.6, 36.0, -7.2, z0))

    # Narrow Single-Lane Fleet Wing + 2 Passing Bays + Blind L-Turn (FLT-01)
    # Main narrow lane: x in [-30..-6], y in [-0.62..0.62]
    # North walls with Passing Bay A at x in [-15.5..-12.5], y in [0.62..2.0]
    parts.append(_wall_seg("f1_flt_n1", -12.5, 0.62, -6.0, 0.62, z0))
    parts.append(_wall_seg("f1_bayA_e", -12.5, 0.62, -12.5, 2.0, z0))
    parts.append(_wall_seg("f1_bayA_n", -15.5, 2.0, -12.5, 2.0, z0))
    parts.append(_wall_seg("f1_bayA_w", -15.5, 0.62, -15.5, 2.0, z0))
    parts.append(_wall_seg("f1_flt_n2", -31.24, 0.62, -15.5, 0.62, z0))
    parts.append(_box_link("f1_bayA_marker", -14.0, 1.31, z0 + 0.004, 2.6, 1.1, 0.008, COLORS["bay"], collision=False))

    # South walls with Passing Bay B at x in [-25.5..-22.5], y in [-2.0..-0.62]
    parts.append(_wall_seg("f1_flt_s1", -22.5, -0.62, -6.0, -0.62, z0))
    parts.append(_wall_seg("f1_bayB_e", -22.5, -2.0, -22.5, -0.62, z0))
    parts.append(_wall_seg("f1_bayB_s", -25.5, -2.0, -22.5, -2.0, z0))
    parts.append(_wall_seg("f1_bayB_w", -25.5, -2.0, -25.5, -0.62, z0))
    parts.append(_wall_seg("f1_flt_s2", -30.0, -0.62, -25.5, -0.62, z0))
    parts.append(_box_link("f1_bayB_marker", -24.0, -1.31, z0 + 0.004, 2.6, 1.1, 0.008, COLORS["bay"], collision=False))

    # Blind L-Intersection South leg: x in [-31.24..-30.0], y in [-12.0..0.62]
    parts.append(_wall_seg("f1_flt_l_w", -31.24, -12.0, -31.24, 0.62, z0))
    parts.append(_wall_seg("f1_flt_l_e", -30.0, -12.0, -30.0, -0.62, z0))
    parts.append(_wall_seg("f1_flt_l_s", -31.24, -12.0, -30.0, -12.0, z0))

    # Visual Floor 1 badge facing elevator exit
    parts.append(_box_link("f1_badge_1", 0.0, -5.85, z0 + 1.5, 0.14, 0.05, 0.90, COLORS["wall"], collision=False))

    xml = _static_model("hospital_floor_1", "".join(parts))
    # Semi-static obstacles (separate models for dynamic relocation in ENV-02)
    xml += _obstacle_model("semistatic_bed_1", 15.0, -7.90, 0.425, 2.1, 1.30, 0.85, COLORS["bed"])
    xml += _obstacle_model("semistatic_cart_1", 22.0, -8.85, 0.45, 1.2, 0.90, 0.90, COLORS["cart"])
    xml += _obstacle_model("semistatic_cart_2", 28.0, -7.95, 0.45, 1.2, 1.10, 0.90, COLORS["cart"])
    return xml


def _build_upper_floor(floor_num: int, z_top: float, accent_color: str) -> str:
    """Build 90% geometrically identical Floor 2 (z=4.0) or Floor 3 (z=8.0) with 10% visual distinction."""
    parts: List[str] = []
    slab_color = COLORS[f"floor_{floor_num}"]

    # Floor slabs with clean elevator shaft cutout (y <= 6.10; shaft occupies y > 6.10)
    parts.append(_floor_slab(f"f{floor_num}_lobby_slab", -6.08, 6.08, -6.08, 6.10, z_top, slab_color))
    parts.append(_floor_slab(f"f{floor_num}_east_slab", 6.08, 22.08, -1.88, 1.88, z_top, slab_color))
    parts.append(_floor_slab(f"f{floor_num}_west_slab", -22.08, -6.08, -1.88, 1.88, z_top, slab_color))

    # Identical walls across Floor 2 and Floor 3 (90% geometric aliasing)
    parts.append(_wall_seg(f"f{floor_num}_lobby_n_w", -6.0, 6.0, -1.0, 6.0, z_top))
    parts.append(_wall_seg(f"f{floor_num}_lobby_n_e", 1.0, 6.0, 6.0, 6.0, z_top))
    parts.append(_wall_seg(f"f{floor_num}_lobby_s", -6.0, -6.0, 6.0, -6.0, z_top))
    parts.append(_wall_seg(f"f{floor_num}_lobby_e_n", 6.0, 1.8, 6.0, 6.0, z_top))
    parts.append(_wall_seg(f"f{floor_num}_lobby_e_s", 6.0, -6.0, 6.0, -1.8, z_top))
    parts.append(_wall_seg(f"f{floor_num}_lobby_w_n", -6.0, 1.8, -6.0, 6.0, z_top))
    parts.append(_wall_seg(f"f{floor_num}_lobby_w_s", -6.0, -6.0, -6.0, -1.8, z_top))

    # East & West corridors [-22..-6] and [6..22]
    parts.append(_wall_seg(f"f{floor_num}_east_n", 6.0, 1.8, 22.0, 1.8, z_top))
    parts.append(_wall_seg(f"f{floor_num}_east_s", 6.0, -1.8, 22.0, -1.8, z_top))
    parts.append(_wall_seg(f"f{floor_num}_east_end", 22.0, -1.8, 22.0, 1.8, z_top))
    parts.append(_wall_seg(f"f{floor_num}_west_n", -22.0, 1.8, -6.0, 1.8, z_top))
    parts.append(_wall_seg(f"f{floor_num}_west_s", -22.0, -1.8, -6.0, -1.8, z_top))
    parts.append(_wall_seg(f"f{floor_num}_west_end", -22.0, -1.8, -22.0, 1.8, z_top))

    # 10% Visual Semantic Distinction (high-contrast color stripes, signbars & pillars)
    # Visible directly by front RGB camera when exiting elevator (at y=2.5 and south wall y=-5.88)
    parts.append(_box_link(f"f{floor_num}_stripe_s", 0.0, -5.89, z_top + 1.20, 11.6, 0.03, 0.35, accent_color, collision=False))
    parts.append(_box_link(f"f{floor_num}_stripe_e", 5.89, 3.9, z_top + 1.20, 0.03, 3.8, 0.35, accent_color, collision=False))
    parts.append(_box_link(f"f{floor_num}_stripe_w", -5.89, 3.9, z_top + 1.20, 0.03, 3.8, 0.35, accent_color, collision=False))

    # Asymmetric visual cue pillars near lobby corners (non-blocking)
    parts.append(_box_link(f"f{floor_num}_pillar_l", -2.8, 2.6, z_top + 1.2, 0.28, 0.28, 2.4, accent_color, collision=True))
    parts.append(_box_link(f"f{floor_num}_pillar_r", 2.8, 2.6, z_top + 1.2, 0.28, 0.28, 2.4, accent_color, collision=True))

    # Floor numeral bars ("II" on Floor 2, "III" on Floor 3) on South wall facing elevator
    if floor_num == 2:
        offsets = [-0.25, 0.25]
    else:
        offsets = [-0.45, 0.0, 0.45]
    for i, ox in enumerate(offsets):
        parts.append(_box_link(f"f{floor_num}_roman_{i}", ox, -5.86, z_top + 1.85, 0.14, 0.04, 0.70, accent_color, collision=False))

    return _static_model(f"hospital_floor_{floor_num}", "".join(parts))


def _build_elevator() -> str:
    """Build real moving 3-floor elevator with prismatic cabin and sliding door."""
    return f"""    <model name="hospital_elevator">
      <static>false</static>
      <pose>0 0 0 0 0 0</pose>

      <link name="shaft_base">
        <inertial><mass>1000.0</mass><inertia><ixx>100</ixx><iyy>100</iyy><izz>100</izz></inertia></inertial>
        <visual name="shaft_back_vis">
          <pose>0.0 8.70 5.5 0 0 0</pose>
          <geometry><box><size>2.80 0.16 11.2</size></box></geometry>
          <material><ambient>0.40 0.42 0.45 1.0</ambient><diffuse>0.40 0.42 0.45 1.0</diffuse></material>
        </visual>
        <visual name="shaft_west_vis">
          <pose>-1.38 7.38 5.5 0 0 0</pose>
          <geometry><box><size>0.12 2.65 11.2</size></box></geometry>
          <material><ambient>0.40 0.42 0.45 0.35</ambient><diffuse>0.40 0.42 0.45 0.35</diffuse></material>
        </visual>
      </link>

      <joint name="shaft_fixed_world" type="fixed">
        <parent>world</parent>
        <child>shaft_base</child>
      </joint>

      <link name="cabin_link">
        <gravity>false</gravity>
        <inertial>
          <mass>200.0</mass>
          <inertia><ixx>80.0</ixx><iyy>80.0</iyy><izz>80.0</izz></inertia>
        </inertial>
        <!-- Cabin floor top flush at z=0.000 when lift_joint=0.0, reaches y=6.115 (1.5 cm from lobby y=6.10) -->
        <visual name="cabin_floor_vis">
          <pose>0.0 7.30 -0.08 0 0 0</pose>
          <geometry><box><size>2.30 2.37 0.16</size></box></geometry>
          <material><ambient>{COLORS["cabin_floor"]}</ambient><diffuse>{COLORS["cabin_floor"]}</diffuse></material>
        </visual>
        <collision name="cabin_floor_col">
          <pose>0.0 7.30 -0.08 0 0 0</pose>
          <geometry><box><size>2.30 2.37 0.16</size></box></geometry>
          <surface><friction><ode><mu>1.2</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>

        <!-- Cabin West wall (starts at y=6.17 to clear sliding door pocket at y=6.135) -->
        <visual name="cabin_west_vis">
          <pose>-1.20 7.335 1.25 0 0 0</pose>
          <geometry><box><size>0.10 2.33 2.50</size></box></geometry>
          <material><ambient>{COLORS["cabin"]}</ambient><diffuse>{COLORS["cabin"]}</diffuse></material>
        </visual>
        <collision name="cabin_west_col">
          <pose>-1.20 7.335 1.25 0 0 0</pose>
          <geometry><box><size>0.10 2.33 2.50</size></box></geometry>
        </collision>

        <!-- Cabin East wall (starts at y=6.17 to clear sliding door pocket at y=6.135) -->
        <visual name="cabin_east_vis">
          <pose>1.20 7.335 1.25 0 0 0</pose>
          <geometry><box><size>0.10 2.33 2.50</size></box></geometry>
          <material><ambient>{COLORS["cabin"]}</ambient><diffuse>{COLORS["cabin"]}</diffuse></material>
        </visual>
        <collision name="cabin_east_col">
          <pose>1.20 7.335 1.25 0 0 0</pose>
          <geometry><box><size>0.10 2.33 2.50</size></box></geometry>
        </collision>

        <!-- Cabin North back wall -->
        <visual name="cabin_north_vis">
          <pose>0.0 8.535 1.25 0 0 0</pose>
          <geometry><box><size>2.50 0.10 2.50</size></box></geometry>
          <material><ambient>{COLORS["cabin"]}</ambient><diffuse>{COLORS["cabin"]}</diffuse></material>
        </visual>
        <collision name="cabin_north_col">
          <pose>0.0 8.535 1.25 0 0 0</pose>
          <geometry><box><size>2.50 0.10 2.50</size></box></geometry>
        </collision>

        <!-- Cabin Roof (y in [6.185, 8.515] clears lobby walls y<=6.08 and floor slabs y<=6.10) -->
        <visual name="cabin_roof_vis">
          <pose>0.0 7.35 2.55 0 0 0</pose>
          <geometry><box><size>2.50 2.33 0.10</size></box></geometry>
          <material><ambient>{COLORS["cabin"]}</ambient><diffuse>{COLORS["cabin"]}</diffuse></material>
        </visual>
        <collision name="cabin_roof_col">
          <pose>0.0 7.35 2.55 0 0 0</pose>
          <geometry><box><size>2.50 2.33 0.10</size></box></geometry>
        </collision>
      </link>

      <joint name="lift_joint" type="prismatic">
        <parent>shaft_base</parent>
        <child>cabin_link</child>
        <axis>
          <xyz>0 0 1</xyz>
          <limit>
            <lower>-0.05</lower>
            <upper>8.05</upper>
            <effort>50000</effort>
            <velocity>1.5</velocity>
          </limit>
        </axis>
      </joint>

      <link name="door_link">
        <gravity>false</gravity>
        <inertial>
          <mass>20.0</mass>
          <inertia><ixx>5.0</ixx><iyy>5.0</iyy><izz>5.0</izz></inertia>
        </inertial>
        <visual name="door_vis">
          <pose>0.0 6.135 1.15 0 0 0</pose>
          <geometry><box><size>1.98 0.03 2.30</size></box></geometry>
          <material><ambient>{COLORS["door"]}</ambient><diffuse>{COLORS["door"]}</diffuse></material>
        </visual>
        <collision name="door_col">
          <pose>0.0 6.135 1.15 0 0 0</pose>
          <geometry><box><size>1.98 0.03 2.30</size></box></geometry>
        </collision>
      </link>

      <joint name="door_joint" type="prismatic">
        <parent>cabin_link</parent>
        <child>door_link</child>
        <axis>
          <xyz>1 0 0</xyz>
          <limit>
            <lower>-0.05</lower>
            <upper>1.95</upper>
            <effort>2000</effort>
            <velocity>1.5</velocity>
          </limit>
        </axis>
      </joint>

      <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
        <joint_name>lift_joint</joint_name>
        <topic>/elevator/lift/cmd_pos</topic>
        <use_velocity_commands>true</use_velocity_commands>
        <p_gain>2.5</p_gain>
        <cmd_max>1.2</cmd_max>
        <cmd_min>-1.2</cmd_min>
        <initial_position>0.0</initial_position>
      </plugin>

      <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
        <joint_name>door_joint</joint_name>
        <topic>/elevator/door/cmd_pos</topic>
        <use_velocity_commands>true</use_velocity_commands>
        <p_gain>4.0</p_gain>
        <cmd_max>1.2</cmd_max>
        <cmd_min>-1.2</cmd_min>
        <initial_position>0.0</initial_position>
      </plugin>

      <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">
        <joint_name>lift_joint</joint_name>
        <joint_name>door_joint</joint_name>
        <topic>/elevator/joint_states</topic>
      </plugin>
    </model>
"""


def generate_sdf() -> str:
    return f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="hospital_3floor">
    <physics name="2ms" type="ignored">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-air-pressure-system" name="gz::sim::systems::AirPressure"/>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>10 -10 25 0 0 0</pose>
      <diffuse>0.85 0.85 0.85 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.2 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
          <surface><friction><ode><mu>1.2</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
          <material><ambient>{COLORS["floor_1"]}</ambient><diffuse>{COLORS["floor_1"]}</diffuse></material>
        </visual>
      </link>
    </model>

{_build_floor1()}
{_build_upper_floor(2, 4.0, COLORS["teal"])}
{_build_upper_floor(3, 8.0, COLORS["amber"])}
{_build_elevator()}
  </world>
</sdf>
"""


def generate_layout_yaml() -> str:
    return """floors:
  floor_1:
    id: 1
    z_m: 0.0
    visual_theme: "neutral"
  floor_2:
    id: 2
    z_m: 4.0
    visual_theme: "teal_roman_ii"
  floor_3:
    id: 3
    z_m: 8.0
    visual_theme: "amber_roman_iii"

elevator:
  shaft_center: [0.0, 7.30]
  lobby_entry: [0.0, 4.80]
  cabin_wait_pose: [0.0, 7.30]
  door_open_pos: 1.85
  door_closed_pos: 0.0

zones:
  corridor_60m:
    floor: 1
    x_range: [6.0, 66.0]
    y_range: [-1.8, 1.8]
    glass_x_range: [25.0, 40.0]
    glass_y: 1.8
  semistatic_wing:
    floor: 1
    x_range: [6.0, 36.0]
    y_range: [-9.6, -7.2]
    obstacles: ["semistatic_bed_1", "semistatic_cart_1", "semistatic_cart_2"]
  fleet_single_lane:
    floor: 1
    x_range: [-30.0, -6.0]
    y_range: [-0.62, 0.62]
    passing_bay_a: [-14.0, 1.31]
    passing_bay_b: [-24.0, -1.31]
    blind_l_corner: [-30.62, 0.0]
    blind_l_south_end: [-30.62, -11.0]
"""


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--out-dir",
        default=os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    )
    args = parser.parse_args()

    sdf_path = os.path.join(args.out_dir, "worlds", "hospital_3floor.sdf")
    yaml_path = os.path.join(args.out_dir, "config", "hospital_layout.yaml")
    os.makedirs(os.path.dirname(sdf_path), exist_ok=True)
    os.makedirs(os.path.dirname(yaml_path), exist_ok=True)

    with open(sdf_path, "w", encoding="utf-8") as f:
        f.write(generate_sdf())
    with open(yaml_path, "w", encoding="utf-8") as f:
        f.write(generate_layout_yaml())

    print(f"Generated {sdf_path} and {yaml_path}")


if __name__ == "__main__":
    main()
