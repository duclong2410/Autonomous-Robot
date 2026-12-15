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
                  inertia: float = 0.01225, yaw: float = 0.0,
                  bicolor: bool = False) -> str:
    yaw_str = "0" if abs(yaw) < 1e-9 else f"{yaw:.6f}"
    if bicolor:
        visuals = f"""        <visual name="visual_red">
          <pose>0.05 0 0 0 0 0</pose>
          <geometry><box><size>{0.5 * size:.4f} {size:.4f} {size:.4f}</size></box></geometry>
          <material><ambient>0.86 0.14 0.14 1</ambient><diffuse>0.86 0.14 0.14 1</diffuse></material>
        </visual>
        <visual name="visual_blue">
          <pose>-0.05 0 0 0 0 0</pose>
          <geometry><box><size>{0.5 * size:.4f} {size:.4f} {size:.4f}</size></box></geometry>
          <material><ambient>0.14 0.34 0.86 1</ambient><diffuse>0.14 0.34 0.86 1</diffuse></material>
        </visual>"""
    else:
        visuals = f"""        <visual name="visual">
          <geometry><box><size>{size:.4f} {size:.4f} {size:.4f}</size></box></geometry>
          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>
        </visual>"""
    return f"""    <model name="{name}">
      <static>false</static>
      <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw_str}</pose>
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
{visuals}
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


def _parse_pose_arg(spec: str) -> tuple[float, float, float] | None:
    if not spec:
        return None
    parts = [float(v.strip()) for v in spec.split(",")]
    if len(parts) != 3:
        raise ValueError(f"Expected x,y,yaw pose, got: {spec!r}")
    return parts[0], parts[1], parts[2]


def _spawn_z(x: float, y: float) -> float:
    if (abs(x) <= 3.0 and abs(y) <= 3.0) or (3.0 <= abs(x) <= 4.0 and -1.8 <= y <= -0.8):
        return 0.6020
    return 0.0020


def build_official_world(robots: str = "red", include_mustika: bool = False,
                         rtf: float | None = None, headless: bool = False,
                         tr_pose: tuple[float, float, float] | None = None,
                         br_pose: tuple[float, float, float] | None = None,
                         fixture: str = "none",
                         sky_layout: str = "v11",
                         sky_visual: str = "yellow") -> str:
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
    g3_overrides = {
        "earth_red_05": (-3.500, -1.480, 0.777),
        "earth_red_15": (-3.500, -1.480, 1.127),
        "earth_blue_01": (3.500, -1.480, 0.777),
        "earth_blue_11": (3.500, -1.480, 1.127),
    } if fixture == "g3_stack" else {}
    for prefix, ox, oy, rgba in (
        ("earth_red", -5.325, 4.675, "1 0 0 1"),
        ("earth_blue", 3.675, 4.675, "0 0 1 1"),
    ):
        idx = 0
        for iz in range(2):
            for iy in range(2):
                for ix in range(5):
                    idx += 1
                    obj_id = f"{prefix}_{idx:02d}"
                    x = ox + ix * (size_e + gap_x)
                    y = oy + iy * (size_e + gap_y)
                    z = (iz + 0.5) * size_e
                    if obj_id in g3_overrides:
                        x, y, z = g3_overrides[obj_id]
                    objects.append(_box_cube_xml(obj_id, x, y, z, size_e, 0.6, rgba, mu=10.1))

    # Sky blocks (Official V1.1 12-block Figure 4 5x5 checkerboard vs legacy competition_ws 3x3)
    size_s = 0.20
    use_bicolor = (sky_visual == "bicolor")
    if sky_layout == "competition_ws":
        sky_gap = 0.20
        idx = 0
        for iy in range(3):
            for ix in range(3):
                idx += 1
                x = -0.4 + ix * (size_s + sky_gap)
                y = -4.65 + iy * (size_s + sky_gap)
                z = 0.5 * size_s
                objects.append(_box_cube_xml(f"sky_{idx:02d}", x, y, z, size_s, 0.22, "1 1 0 1", mu=10.1,
                                             bicolor=use_bicolor))
    else:
        sky_c = (0.0, -4.25)
        sky_v11_cells = [
            (-0.4,  0.4,  0.5 * math.pi), (0.0,  0.4, math.pi),      (0.4,  0.4, -0.5 * math.pi),
            (-0.2,  0.2,  0.0),                                      (0.2,  0.2,  0.0),
            (-0.4,  0.0, -0.5 * math.pi),                            (0.4,  0.0,  0.5 * math.pi),
            (-0.2, -0.2,  math.pi),                                  (0.2, -0.2,  math.pi),
            (-0.4, -0.4,  0.5 * math.pi), (0.0, -0.4, 0.0),          (0.4, -0.4, -0.5 * math.pi),
        ]
        i_sky = 0.22 * (size_s ** 2 + size_s ** 2) / 12.0  # 0.001467 kg*m^2
        for idx, (dx, dy, syaw) in enumerate(sky_v11_cells, 1):
            objects.append(_box_cube_xml(
                f"sky_{idx:02d}", sky_c[0] + dx, sky_c[1] + dy, 0.5 * size_s,
                size_s, 0.22, "1 1 0 1", mu=10.1, inertia=i_sky, yaw=syaw, bicolor=use_bicolor,
            ))

    if include_mustika:
        objects.append(_mustika_xml())

    robot_includes: list[str] = []
    if robots in ("red", "blue", "both"):
        teams = ("red", "blue") if robots == "both" else (robots,)
        yaw = 0.5 * math.pi
        for team in teams:
            sign = 1.0 if team == "red" else -1.0
            trx, try_, tryaw = tr_pose if (tr_pose is not None and (robots == team or team == "red")) else (sign * -5.15, -5.2050, yaw)
            brx, bry, bryaw = br_pose if (br_pose is not None and (robots == team or team == "red")) else (sign * -4.35, -5.2300, yaw)
            trz, brz = _spawn_z(trx, try_), _spawn_z(brx, bry)
            robot_includes.append(f"""    <include>
      <uri>model://tr_robot_{team}</uri>
      <name>{team}_tr</name>
      <pose>{trx:.4f} {try_:.4f} {trz:.4f} 0 0 {tryaw:.6f}</pose>
    </include>
    <include>
      <uri>model://br_robot_{team}</uri>
      <name>{team}_br</name>
      <pose>{brx:.4f} {bry:.4f} {brz:.4f} 0 0 {bryaw:.6f}</pose>
    </include>""")

    insertion = "\n" + extra_plugins + "\n" + "\n".join(objects) + "\n" + "\n".join(robot_includes) + "\n  </world>"
    return base.replace("</world>", insertion, 1)


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate official competition arena practice SDF")
    parser.add_argument("--robots", choices=["none", "red", "blue", "both"], default="red")
    parser.add_argument("--with-mustika", action="store_true")
    parser.add_argument("--rtf", type=float, default=1.0)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--tr-pose", default="")
    parser.add_argument("--br-pose", default="")
    parser.add_argument("--fixture", choices=["none", "g3_stack"], default="none")
    parser.add_argument("--sky-layout", choices=["v11", "competition_ws"], default="v11")
    parser.add_argument("--sky-visual", choices=["yellow", "bicolor"], default="yellow")
    parser.add_argument("--output", type=Path, default=ROOT / "artifacts" / "official_world.sdf")
    args = parser.parse_args()

    args.output.parent.mkdir(parents=True, exist_ok=True)
    xml = build_official_world(
        robots=args.robots,
        include_mustika=args.with_mustika,
        rtf=args.rtf,
        headless=args.headless,
        tr_pose=_parse_pose_arg(args.tr_pose),
        br_pose=_parse_pose_arg(args.br_pose),
        fixture=args.fixture,
        sky_layout=args.sky_layout,
        sky_visual=args.sky_visual,
    )
    args.output.write_text(xml, encoding="utf-8")
    print(f"Generated official practice world at {args.output} (robots={args.robots}, mustika={args.with_mustika})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
