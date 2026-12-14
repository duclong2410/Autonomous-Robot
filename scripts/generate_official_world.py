#!/usr/bin/env python3
"""Generate an official-field Gazebo practice world from sim/worlds/robocon2027_arena.sdf.

Preserves the instructor's unmodified robocon2027_field mesh/collision and physics
profile (ODE, max_step_size=0.01) while spawning competition_ws Earth/Sky cubes,
optional Mustika, and selected autonomous TR/BR robot models.
"""

import argparse
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ARENA_TEMPLATE = ROOT / "sim" / "worlds" / "robocon2027_arena.sdf"


def _box_cube_xml(name: str, x: float, y: float, z: float, size: float,
                  mass: float, rgba: str, mu: float = 10.1,
                  inertia: float = 0.01225) -> str:
    return f"""    <model name="{name}">
      <static>false</static>
      <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>
      <link name="cube">
        <inertial>
          <mass>{mass:.4f}</mass>
          <inertia>
            <ixx>{inertia:.5f}</ixx><iyy>{inertia:.5f}</iyy><izz>{inertia:.5f}</izz>
            <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
          </inertia>
        </inertial>
        <collision name="collision">
          <geometry><box><size>{size:.4f} {size:.4f} {size:.4f}</size></box></geometry>
          <surface><friction><ode><mu>{mu:.3f}</mu><mu2>{mu:.3f}</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><box><size>{size:.4f} {size:.4f} {size:.4f}</size></box></geometry>
          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>
        </visual>
      </link>
    </model>"""


def _mustika_xml() -> str:
    r = 0.105
    mass = 0.35
    iner = 0.4 * mass * r * r
    return f"""    <model name="mustika_01">
      <static>false</static>
      <pose>0.0000 4.2500 {0.500 + r:.4f} 0 0 0</pose>
      <link name="sphere">
        <inertial>
          <mass>{mass:.4f}</mass>
          <inertia><ixx>{iner:.6f}</ixx><iyy>{iner:.6f}</iyy><izz>{iner:.6f}</izz></inertia>
        </inertial>
        <collision name="collision">
          <geometry><sphere><radius>{r:.4f}</radius></sphere></geometry>
          <surface><friction><ode><mu>0.95</mu><mu2>0.95</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><sphere><radius>{r:.4f}</radius></sphere></geometry>
          <material><ambient>0.95 0.78 0.09 1</ambient><diffuse>0.95 0.78 0.09 1</diffuse></material>
        </visual>
      </link>
    </model>"""


def build_official_world(robots: str = "red", include_mustika: bool = False,
                         rtf: float | None = None, headless: bool = False) -> str:
    base = ARENA_TEMPLATE.read_text(encoding="utf-8")
    if "</world>" not in base:
        raise ValueError(f"Invalid arena SDF template: {ARENA_TEMPLATE}")

    # Optionally update RTF for stress runs while preserving max_step_size=0.01;
    # keep exact instructor <real_time_factor>1</real_time_factor> & <real_time_update_rate>100</real_time_update_rate> at rtf=1.0
    if rtf is not None and rtf > 0.0 and abs(rtf - 1.0) > 1e-6:
        update_rate = int(round(rtf / 0.01))
        base = base.replace("<real_time_factor>1</real_time_factor>",
                            f"<real_time_factor>{rtf:.3f}</real_time_factor>")
        base = base.replace("<real_time_update_rate>100</real_time_update_rate>",
                            f"<real_time_update_rate>{update_rate}</real_time_update_rate>")

    # Strip <gui> block in headless mode to prevent GUI plugin loading warnings/overheads
    if headless and "<gui " in base and "</gui>" in base:
        g0 = base.index("<gui ")
        g1 = base.index("</gui>") + len("</gui>")
        base = base[:g0] + base[g1:]

    # Local robot SDF models use Gazebo Imu & Contact sensors
    extra_plugins = """    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>"""

    objects: list[str] = []
    # Earth blocks (competition.launch.py exact 5x2x2 grids: pitch 0.41 x 0.50, mass=0.6, mu=10.1)
    size_e = 0.35
    gap_x, gap_y = 0.06, 0.15
    for prefix, ox, oy, rgba in (
        ("earth_red", -5.325, 4.675, "1 0 0 1"),
        ("earth_blue", 3.675, 4.675, "0 0 1 1"),
    ):
        idx = 0
        for iz in range(2):
            for iy in range(2):
                for ix in range(5):
                    idx += 1
                    x = ox + ix * (size_e + gap_x)
                    y = oy + iy * (size_e + gap_y)
                    z = (iz + 0.5) * size_e
                    objects.append(_box_cube_xml(f"{prefix}_{idx:02d}", x, y, z, size_e, 0.6, rgba, mu=10.1))

    # Sky blocks (competition.launch.py exact 3x3x1 yellow grid: pitch 0.40 x 0.40, mass=0.22, inertia=0.01225, mu=10.1)
    size_s = 0.20
    sky_gap = 0.20
    idx = 0
    for iy in range(3):
        for ix in range(3):
            idx += 1
            x = -0.4 + ix * (size_s + sky_gap)
            y = -4.65 + iy * (size_s + sky_gap)
            z = 0.5 * size_s
            objects.append(_box_cube_xml(f"sky_{idx:02d}", x, y, z, size_s, 0.22, "1 1 0 1", mu=10.1))

    if include_mustika:
        objects.append(_mustika_xml())

    robot_includes: list[str] = []
    if robots in ("red", "blue", "both"):
        teams = ("red", "blue") if robots == "both" else (robots,)
        yaw = 0.5 * math.pi
        for team in teams:
            sign = 1.0 if team == "red" else -1.0
            robot_includes.append(f"""    <include>
      <uri>model://tr_robot_{team}</uri>
      <name>{team}_tr</name>
      <pose>{sign * -5.15:.4f} -5.1500 0.0020 0 0 {yaw:.6f}</pose>
    </include>
    <include>
      <uri>model://br_robot_{team}</uri>
      <name>{team}_br</name>
      <pose>{sign * -4.35:.4f} -5.1500 0.0020 0 0 {yaw:.6f}</pose>
    </include>""")

    insertion = "\n" + extra_plugins + "\n" + "\n".join(objects) + "\n" + "\n".join(robot_includes) + "\n  </world>"
    return base.replace("</world>", insertion, 1)


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate official competition arena practice SDF")
    parser.add_argument("--robots", choices=["none", "red", "blue", "both"], default="red")
    parser.add_argument("--with-mustika", action="store_true")
    parser.add_argument("--rtf", type=float, default=1.0)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--output", type=Path, default=ROOT / "artifacts" / "official_world.sdf")
    args = parser.parse_args()

    args.output.parent.mkdir(parents=True, exist_ok=True)
    xml = build_official_world(
        robots=args.robots,
        include_mustika=args.with_mustika,
        rtf=args.rtf,
        headless=args.headless,
    )
    args.output.write_text(xml, encoding="utf-8")
    print(f"Generated official practice world at {args.output} (robots={args.robots}, mustika={args.with_mustika})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
