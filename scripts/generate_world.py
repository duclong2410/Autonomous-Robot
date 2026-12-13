#!/usr/bin/env python3
"""Generate ABU Robocon 2027 SDF models and worlds from config/field_v1_1.yaml."""

import argparse
import math
import random
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parent.parent


def rgb_norm(rgb: list[int]) -> str:
    return f"{rgb[0] / 255.0:.4f} {rgb[1] / 255.0:.4f} {rgb[2] / 255.0:.4f} 1.0"


def box_inertia(mass: float, sx: float, sy: float, sz: float) -> str:
    ixx = mass * (sy * sy + sz * sz) / 12.0
    iyy = mass * (sx * sx + sz * sz) / 12.0
    izz = mass * (sx * sx + sy * sy) / 12.0
    return f"<mass>{mass:.6f}</mass><inertia><ixx>{ixx:.6f}</ixx><iyy>{iyy:.6f}</iyy><izz>{izz:.6f}</izz></inertia>"


def sphere_inertia(mass: float, r: float) -> str:
    inertia = 0.4 * mass * r * r
    return f"<mass>{mass:.6f}</mass><inertia><ixx>{inertia:.6f}</ixx><iyy>{inertia:.6f}</iyy><izz>{inertia:.6f}</izz></inertia>"


def static_box(name: str, cx: float, cy: float, cz: float, sx: float, sy: float, sz: float,
               rgb: list[int], roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0,
               collide: bool = True, mu: float = 0.9) -> str:
    c = rgb_norm(rgb)
    col = ""
    if collide:
        col = f"""
      <collision name="{name}_col">
        <pose>{cx:.6f} {cy:.6f} {cz:.6f} {roll:.6f} {pitch:.6f} {yaw:.6f}</pose>
        <geometry><box><size>{sx:.6f} {sy:.6f} {sz:.6f}</size></box></geometry>
        <surface><friction><ode><mu>{mu:.3f}</mu><mu2>{mu:.3f}</mu2></ode></friction></surface>
      </collision>"""
    return f"""{col}
      <visual name="{name}_vis">
        <pose>{cx:.6f} {cy:.6f} {cz:.6f} {roll:.6f} {pitch:.6f} {yaw:.6f}</pose>
        <geometry><box><size>{sx:.6f} {sy:.6f} {sz:.6f}</size></box></geometry>
        <material><ambient>{c}</ambient><diffuse>{c}</diffuse><specular>0.08 0.08 0.08 1</specular></material>
      </visual>"""


def static_decal(name: str, cx: float, cy: float, top_z: float, sx: float, sy: float, rgb: list[int]) -> str:
    # Non-colliding surface layer sitting flush 0.5mm above supporting surface
    return static_box(name, cx, cy, top_z + 0.0005, sx, sy, 0.001, rgb, collide=False)


def hollow_pillar(name: str, cx: float, cy: float, base_z: float, height: float,
                  outer_d: float, inner_d: float, depth: float, rgb: list[int]) -> str:
    # Solid lower cylinder + 12-segment ring collar forming physical concave receptacle (depth=0.100m, inner_d=0.180m)
    c = rgb_norm(rgb)
    r_out = outer_d * 0.5
    r_in = inner_d * 0.5
    solid_h = height - depth
    solid_cz = base_z + solid_h * 0.5
    links = [f"""      <collision name="{name}_base_col">
        <pose>{cx:.6f} {cy:.6f} {solid_cz:.6f} 0 0 0</pose>
        <geometry><cylinder><radius>{r_out:.6f}</radius><length>{solid_h:.6f}</length></cylinder></geometry>
        <surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction></surface>
      </collision>
      <visual name="{name}_base_vis">
        <pose>{cx:.6f} {cy:.6f} {solid_cz:.6f} 0 0 0</pose>
        <geometry><cylinder><radius>{r_out:.6f}</radius><length>{solid_h:.6f}</length></cylinder></geometry>
        <material><ambient>{c}</ambient><diffuse>{c}</diffuse></material>
      </visual>"""]

    # 12 segments forming the receptacle wall from base_z + solid_h to base_z + height
    n_seg = 12
    wall_t = r_out - r_in
    r_mid = 0.5 * (r_out + r_in)
    seg_w = 2.0 * r_out * math.sin(math.pi / n_seg) * 1.04
    rim_cz = base_z + solid_h + depth * 0.5
    for i in range(n_seg):
        theta = 2.0 * math.pi * i / n_seg
        sx = cx + r_mid * math.cos(theta)
        sy = cy + r_mid * math.sin(theta)
        links.append(static_box(
            f"{name}_rim_{i}", sx, sy, rim_cz,
            wall_t, seg_w, depth, rgb, yaw=theta, collide=True, mu=0.8
        ))
    return "\n".join(links)


def write_object_models(cfg: dict, seed_profile: dict) -> None:
    size_scale = float(seed_profile.get("block_size_scale", 1.0))
    mass_scale = float(seed_profile.get("mass_scale", 1.0))

    # Earth Blocks (Red & Blue)
    eb = cfg["objects"]["earth_block"]
    es = eb["size"] * size_scale
    em = eb["mass"] * mass_scale
    for team, rgb in (("red", eb["red_rgb"]), ("blue", eb["blue_rgb"])):
        mdir = ROOT / "sim" / "models" / f"earth_block_{team}"
        mdir.mkdir(parents=True, exist_ok=True)
        (mdir / "model.config").write_text(f"""<?xml version="1.0"?>
<model>
  <name>earth_block_{team}</name>
  <version>1.1</version>
  <sdf version="1.9">model.sdf</sdf>
</model>
""", encoding="utf-8")
        c = rgb_norm(rgb)
        (mdir / "model.sdf").write_text(f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="earth_block_{team}">
    <link name="link">
      <inertial>{box_inertia(em, es, es, es)}</inertial>
      <collision name="collision">
        <geometry><box><size>{es:.6f} {es:.6f} {es:.6f}</size></box></geometry>
        <surface>
          <friction><ode><mu>0.85</mu><mu2>0.85</mu2></ode></friction>
          <contact><ode><kp>50000</kp><kd>500</kd></ode></contact>
        </surface>
      </collision>
      <visual name="visual">
        <geometry><box><size>{es:.6f} {es:.6f} {es:.6f}</size></box></geometry>
        <material><ambient>{c}</ambient><diffuse>{c}</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>
""", encoding="utf-8")

    # Sky Block (Red on +x local, Blue on -x local)
    sb = cfg["objects"]["sky_block"]
    ss = sb["size"] * size_scale
    sm = sb["mass"] * mass_scale
    half = ss * 0.5
    qtr = ss * 0.25
    cr = rgb_norm(sb["red_rgb"])
    cb = rgb_norm(sb["blue_rgb"])
    sdir = ROOT / "sim" / "models" / "sky_block"
    sdir.mkdir(parents=True, exist_ok=True)
    (sdir / "model.config").write_text("""<?xml version="1.0"?>
<model>
  <name>sky_block</name>
  <version>1.1</version>
  <sdf version="1.9">model.sdf</sdf>
</model>
""", encoding="utf-8")
    (sdir / "model.sdf").write_text(f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="sky_block">
    <link name="link">
      <inertial>{box_inertia(sm, ss, ss, ss)}</inertial>
      <collision name="collision">
        <geometry><box><size>{ss:.6f} {ss:.6f} {ss:.6f}</size></box></geometry>
        <surface>
          <friction><ode><mu>0.85</mu><mu2>0.85</mu2></ode></friction>
          <contact><ode><kp>50000</kp><kd>500</kd></ode></contact>
        </surface>
      </collision>
      <visual name="red_half">
        <pose>{qtr:.6f} 0 0 0 0 0</pose>
        <geometry><box><size>{half:.6f} {ss:.6f} {ss:.6f}</size></box></geometry>
        <material><ambient>{cr}</ambient><diffuse>{cr}</diffuse></material>
      </visual>
      <visual name="blue_half">
        <pose>{-qtr:.6f} 0 0 0 0 0</pose>
        <geometry><box><size>{half:.6f} {ss:.6f} {ss:.6f}</size></box></geometry>
        <material><ambient>{cb}</ambient><diffuse>{cb}</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>
""", encoding="utf-8")

    # Mustika sphere
    mk = cfg["objects"]["mustika"]
    mr = mk["radius"] * size_scale
    mm = mk["mass"] * mass_scale
    cy = rgb_norm(mk["yellow_rgb"])
    cbm = rgb_norm(mk["blue_rgb"])
    kdir = ROOT / "sim" / "models" / "mustika"
    kdir.mkdir(parents=True, exist_ok=True)
    (kdir / "model.config").write_text("""<?xml version="1.0"?>
<model>
  <name>mustika</name>
  <version>1.1</version>
  <sdf version="1.9">model.sdf</sdf>
</model>
""", encoding="utf-8")
    (kdir / "model.sdf").write_text(f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="mustika">
    <link name="link">
      <inertial>{sphere_inertia(mm, mr)}</inertial>
      <collision name="collision">
        <geometry><sphere><radius>{mr:.6f}</radius></sphere></geometry>
        <surface>
          <friction><ode><mu>0.95</mu><mu2>0.95</mu2></ode></friction>
          <bounce><restitution_coefficient>0.25</restitution_coefficient></bounce>
        </surface>
      </collision>
      <visual name="yellow_core">
        <geometry><sphere><radius>{mr:.6f}</radius></sphere></geometry>
        <material><ambient>{cy}</ambient><diffuse>{cy}</diffuse></material>
      </visual>
      <visual name="blue_band">
        <geometry><cylinder><radius>{mr * 1.002:.6f}</radius><length>{mr * 0.65:.6f}</length></cylinder></geometry>
        <material><ambient>{cbm}</ambient><diffuse>{cbm}</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>
""", encoding="utf-8")


def generate_field_model_sdf(cfg: dict) -> str:
    f = cfg["field"]
    red = f["red_side"]
    blue = f["blue_side"]
    l1 = f["level1"]
    l2 = f["level2"]
    b = f["boundaries"]
    parts = []

    # 1. Ground collision floor (single seamless 11x11m top at z=0)
    parts.append(static_box("ground_red", -2.75, 0.0, -0.020, 5.500, 11.000, 0.040, red["ground_color_rgb"]))
    parts.append(static_box("ground_blue", 2.75, 0.0, -0.020, 5.500, 11.000, 0.040, blue["ground_color_rgb"]))

    # Ground Shared Areas (decals at z=0)
    gs_sky = f["shared_areas"]["ground_sky"]
    parts.append(static_decal("ground_shared_sky", gs_sky["center"][0], gs_sky["center"][1], 0.0,
                              gs_sky["size_x"], gs_sky["size_y"], gs_sky["color_rgb"]))
    gs_mk = f["shared_areas"]["ground_mustika"]
    parts.append(static_decal("ground_shared_mustika", gs_mk["center"][0], gs_mk["center"][1], 0.0,
                              gs_mk["size_x"], gs_mk["size_y"], gs_mk["color_rgb"]))

    # 2. Outer Game Field Boundary (thickness 0.050, height 0.100, inner face +-5.500)
    ft = b["outer_fence"]["thickness"]
    fh = b["outer_fence"]["height"]
    fc = b["outer_fence"]["color_rgb"]
    parts.append(static_box("fence_north", 0.0, 5.500 + ft * 0.5, fh * 0.5, 11.000 + 2 * ft, ft, fh, fc))
    parts.append(static_box("fence_south", 0.0, -5.500 - ft * 0.5, fh * 0.5, 11.000 + 2 * ft, ft, fh, fc))
    parts.append(static_box("fence_west", -5.500 - ft * 0.5, 0.0, fh * 0.5, ft, 11.000, fh, fc))
    parts.append(static_box("fence_east", 5.500 + ft * 0.5, 0.0, fh * 0.5, ft, 11.000, fh, fc))

    # 3. Center Divider segments on Ground and L1
    cdt = b["center_divider"]["thickness"]
    cdh = b["center_divider"]["height"]
    cdc = b["center_divider"]["color_rgb"]
    for idx, (y0, y1) in enumerate(b["center_divider"]["ground_segments_y"]):
        parts.append(static_box(f"center_div_gnd_{idx}", 0.0, 0.5 * (y0 + y1), cdh * 0.5, cdt, y1 - y0, cdh, cdc))
    for idx, (y0, y1) in enumerate(b["center_divider"]["l1_segments_y"]):
        parts.append(static_box(f"center_div_l1_{idx}", 0.0, 0.5 * (y0 + y1), l1["top_z"] + cdh * 0.5, cdt, y1 - y0, cdh, cdc))

    # 4. Level 1 Platform (6x6m, top z=0.600)
    l1t = l1["thickness"]
    l1_cz = l1["top_z"] - l1t * 0.5
    parts.append(static_box("l1_floor_red", -1.500, 0.0, l1_cz, 3.000, 6.000, l1t, red["l1_color_rgb"]))
    parts.append(static_box("l1_floor_blue", 1.500, 0.0, l1_cz, 3.000, 6.000, l1t, blue["l1_color_rgb"]))
    # L1 Side Walls (grey skirt from z=0 to z=0.55)
    sw_h = l1["top_z"] - l1t
    sw_cz = sw_h * 0.5
    parts.append(static_box("l1_wall_n", 0.0, 2.985, sw_cz, 6.000, 0.030, sw_h, l1["side_wall_color_rgb"]))
    parts.append(static_box("l1_wall_s", 0.0, -2.985, sw_cz, 6.000, 0.030, sw_h, l1["side_wall_color_rgb"]))
    parts.append(static_box("l1_wall_w", -2.985, 0.0, sw_cz, 0.030, 5.940, sw_h, l1["side_wall_color_rgb"]))
    parts.append(static_box("l1_wall_e", 2.985, 0.0, sw_cz, 0.030, 5.940, sw_h, l1["side_wall_color_rgb"]))

    # L1 Perimeter Barrier (30mm thick, 50mm high inside 6x6 outline)
    pbt = b["l1_perimeter_barrier"]["thickness"]
    pbh = b["l1_perimeter_barrier"]["height"]
    pbc = b["l1_perimeter_barrier"]["color_rgb"]
    pbz = l1["top_z"] + pbh * 0.5
    parts.append(static_box("l1_barrier_n", 0.0, 3.000 - pbt * 0.5, pbz, 6.000, pbt, pbh, pbc))
    parts.append(static_box("l1_barrier_s", 0.0, -3.000 + pbt * 0.5, pbz, 6.000, pbt, pbh, pbc))
    for side_name, sx in (("w", -3.000 + pbt * 0.5), ("e", 3.000 - pbt * 0.5)):
        for idx, (y0, y1) in enumerate(b["l1_perimeter_barrier"]["side_y_segments"]):
            # clip inside N/S barrier thickness
            cy0 = max(y0, -2.970)
            cy1 = min(y1, 2.970)
            parts.append(static_box(f"l1_barrier_{side_name}_{idx}", sx, 0.5 * (cy0 + cy1), pbz, pbt, cy1 - cy0, pbh, pbc))

    # L1 Shared decals
    for name in ("l1_south", "l1_north"):
        s = f["shared_areas"][name]
        parts.append(static_decal(f"decal_{name}", s["center"][0], s["center"][1], l1["top_z"], s["size_x"], s["size_y"], s["color_rgb"]))

    # 5. Level 2 Platform (3x3m, top z=0.900, solid 0.300m block on L1)
    l2_cz = l1["top_z"] + l2["step_height_above_l1"] * 0.5
    parts.append(static_box("l2_platform", 0.0, 0.0, l2_cz, l2["size_x"], l2["size_y"], l2["step_height_above_l1"], l2["floor_color_rgb"]))

    # 6. Team-specific Start/Retry, Storage, Transfer, Ramp, Stairs, L1 Retry (Red & mirrored Blue)
    for sign, team, side in ((-1.0, "red", red), (1.0, "blue", blue)):
        for z in red["start_retry_zones"]:
            parts.append(static_decal(
                f"{team}_{z['name']}", -sign * z["center"][0], z["center"][1], 0.0,
                z["size_x"], z["size_y"], side["start_retry_color_rgb"]
            ))
        st = red["storage_area"]
        parts.append(static_decal(
            f"{team}_storage", -sign * st["center"][0], st["center"][1], 0.0,
            st["size_x"], st["size_y"], side["storage_color_rgb"]
        ))
        tr = red["transfer_area"]
        parts.append(static_box(
            f"{team}_transfer", -sign * tr["center"][0], tr["center"][1], tr["top_z"] - 0.025,
            tr["size_x"], tr["size_y"], 0.050, side["transfer_color_rgb"]
        ))
        # Transfer supporting posts/skirt so side LiDAR sees Transfer structure cleanly
        parts.append(static_box(
            f"{team}_transfer_base", -sign * tr["center"][0], tr["center"][1], (tr["top_z"] - 0.050) * 0.5,
            tr["size_x"] - 0.02, tr["size_y"] - 0.02, tr["top_z"] - 0.050, l1["side_wall_color_rgb"]
        ))

        # Ramp: from (x_mid, y=2.700, z=0) up to (x_mid, y=-0.800, z=0.600)
        rp = red["ramp"]
        rx = -sign * 0.5 * (rp["x_min"] + rp["x_max"])
        ry_mid = 0.5 * (rp["y_bottom"] + rp["y_top"])
        r_horiz = rp["horiz_length"]
        r_rise = rp["rise_z"]
        r_len = math.hypot(r_horiz, r_rise)
        r_ang = math.atan2(r_rise, r_horiz)
        slab_t = 0.040
        # Top surface goes from (y=2.7, z=0) to (y=-0.8, z=0.6); normal points (+0, +sin, +cos), so roll = -r_ang
        rcz = 0.5 * r_rise - 0.5 * slab_t * math.cos(r_ang)
        rcy = ry_mid + 0.5 * slab_t * math.sin(r_ang)
        parts.append(static_box(
            f"{team}_ramp", rx, rcy, rcz, rp["width_x"], r_len, slab_t,
            side["ramp_color_rgb"], roll=-r_ang, mu=0.95
        ))

        # Stairs: 3 steps from y=-2.700 to y=-1.800 (each step 0.300 long, rising 0.150, 0.300, 0.450)
        sp = red["stairs"]
        sx = -sign * 0.5 * (sp["x_min"] + sp["x_max"])
        for k in range(sp["num_steps"]):
            sh = (k + 1) * sp["step_height"]
            sy = sp["y_bottom"] + (k + 0.5) * sp["step_length"]
            parts.append(static_box(
                f"{team}_stair_{k}", sx, sy, sh * 0.5,
                sp["width_x"], sp["step_length"], sh, side["stairs_color_rgb"]
            ))

        # L1 Retry decal
        lr = red["l1_retry_zone"]
        parts.append(static_decal(
            f"{team}_l1_retry", -sign * lr["center"][0], lr["center"][1], l1["top_z"],
            lr["size_x"], lr["size_y"], side["l1_retry_color_rgb"]
        ))

    # 7. Building Spots (10 green squares)
    bs_sx = f["building_spots"]["size_x"]
    bs_sy = f["building_spots"]["size_y"]
    bs_rgb = f["building_spots"]["color_rgb"]
    for spot in f["building_spots"]["spots"]:
        parts.append(static_decal(
            f"spot_{spot['id']}", spot["center"][0], spot["center"][1], spot["center"][2],
            bs_sx, bs_sy, bs_rgb
        ))

    # 8. Mustika Pillar & Central Pillar with physical concave receptacles
    mp = f["pillars"]["mustika_pillar"]
    parts.append(hollow_pillar(
        "mustika_pillar", mp["center"][0], mp["center"][1], mp["base_z"], mp["height"],
        mp["outer_diameter"], mp["receptacle_diameter"], mp["receptacle_depth"], mp["color_rgb"]
    ))
    cp = f["pillars"]["central_pillar"]
    parts.append(hollow_pillar(
        "central_pillar", cp["center"][0], cp["center"][1], cp["base_z"], cp["height"],
        cp["outer_diameter"], cp["receptacle_diameter"], cp["receptacle_depth"], cp["color_rgb"]
    ))

    return f"""  <model name="robocon2027_field">
    <static>true</static>
    <link name="field_link">
{chr(10).join(parts)}
    </link>
  </model>"""


def generate_objects_includes(cfg: dict, seed: int, seed_profile: dict) -> str:
    rng = random.Random(seed)
    jitter = float(seed_profile.get("pose_jitter_xy_m", 0.0))
    size_scale = float(seed_profile.get("block_size_scale", 1.0))
    includes = []

    # 1. Earth Blocks: 20 Red + 20 Blue in Storage Areas (5x2x2)
    eb = cfg["objects"]["earth_block"]
    es = eb["size"] * size_scale
    st_red = cfg["field"]["red_side"]["storage_area"]["center"]
    for team, sign in (("red", 1.0), ("blue", -1.0)):
        idx = 1
        cx0 = sign * st_red[0]
        cy0 = st_red[1]
        for dx in eb["storage_x_offsets"]:
            for dy in eb["storage_y_offsets"]:
                jx = rng.uniform(-jitter, jitter) if jitter > 0 else 0.0
                jy = rng.uniform(-jitter, jitter) if jitter > 0 else 0.0
                for layer in range(eb["storage_stack_height"]):
                    px = cx0 + sign * dx + jx
                    py = cy0 + dy + jy
                    pz = (layer + 0.5) * es + 0.001
                    includes.append(f"""  <include>
    <uri>model://earth_block_{team}</uri>
    <name>earth_{team}_{idx:02d}</name>
    <pose>{px:.6f} {py:.6f} {pz:.6f} 0 0 0</pose>
  </include>""")
                    idx += 1

    # 2. Sky Blocks: 12 units on 5x5 Figure 4 grid
    sb = cfg["objects"]["sky_block"]
    ss = sb["size"] * size_scale
    gs = cfg["field"]["shared_areas"]["ground_sky"]
    gx0, gy0 = gs["center"][0], gs["center"][1]
    cell = gs["cell_size"]
    yaw_map = {"+x": 0.0, "-x": math.pi, "+y": 0.5 * math.pi, "-y": -0.5 * math.pi}
    s_idx = 1
    for r_idx, row in enumerate(sb["figure4_grid"]):
        py = gy0 + (2 - r_idx) * cell
        for c_idx, token in enumerate(row):
            if token == ".":
                continue
            px = gx0 + (c_idx - 2) * cell
            jx = rng.uniform(-jitter * 0.4, jitter * 0.4) if jitter > 0 else 0.0
            jy = rng.uniform(-jitter * 0.4, jitter * 0.4) if jitter > 0 else 0.0
            pz = 0.5 * ss + 0.001
            includes.append(f"""  <include>
    <uri>model://sky_block</uri>
    <name>sky_{s_idx:02d}</name>
    <pose>{px + jx:.6f} {py + jy:.6f} {pz:.6f} 0 0 {yaw_map[token]:.6f}</pose>
  </include>""")
            s_idx += 1

    # 3. Mustika sphere seated in Mustika Pillar receptacle (base z=0.400, radius=0.105 -> center z=0.506)
    mk = cfg["objects"]["mustika"]
    mr = mk["radius"] * size_scale
    mp = cfg["field"]["pillars"]["mustika_pillar"]
    mz = (mp["height"] - mp["receptacle_depth"]) + mr + 0.002
    includes.append(f"""  <include>
    <uri>model://mustika</uri>
    <name>mustika_01</name>
    <pose>{mp['center'][0]:.6f} {mp['center'][1]:.6f} {mz:.6f} 0 0 0</pose>
  </include>""")

    return "\n".join(includes)


def build_world_sdf(cfg: dict, seed: int, seed_profile: dict, include_robots: str | None = None,
                    physics_step: float = 0.002, rtf: float = 1.0) -> str:
    ambient = float(seed_profile.get("ambient_scale", 1.0))
    light_val = min(1.0, 0.85 * ambient)
    field_xml = generate_field_model_sdf(cfg)
    objects_xml = generate_objects_includes(cfg, seed, seed_profile)

    robots_xml = ""
    if include_robots in ("red", "blue", "both"):
        teams = ("red", "blue") if include_robots == "both" else (include_robots,)
        red_zones = cfg["field"]["red_side"]["start_retry_zones"]
        tr_z = red_zones[0]["center"]
        br_z = red_zones[1]["center"]
        robot_chunks = []
        for team in teams:
            sign = 1.0 if team == "red" else -1.0
            yaw = 0.5 * math.pi  # Facing +y (toward Storage / Ramp)
            robot_chunks.append(f"""  <include>
    <uri>model://tr_robot_{team}</uri>
    <name>{team}_tr</name>
    <pose>{sign * tr_z[0]:.6f} {tr_z[1]:.6f} 0.001 0 0 {yaw:.6f}</pose>
  </include>
  <include>
    <uri>model://br_robot_{team}</uri>
    <name>{team}_br</name>
    <pose>{sign * br_z[0]:.6f} {br_z[1]:.6f} 0.001 0 0 {yaw:.6f}</pose>
  </include>""")
        robots_xml = "\n".join(robot_chunks)

    update_rate = 0 if rtf <= 0.0 else int(round(rtf / physics_step))
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="robocon2027">
    <physics name="dart_physics" type="dart">
      <max_step_size>{physics_step:.6f}</max_step_size>
      <real_time_factor>{rtf:.3f}</real_time_factor>
      <real_time_update_rate>{update_rate}</real_time_update_rate>
    </physics>

    <!-- Note: gz-sim-sensors-system omitted intentionally because system gz-rendering8 shaders are absent;
         robocon_sim_sensors generates occluded noisy LiDAR & RGB-D streams from Gazebo world poses. -->
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>

    <gravity>0 0 -9.80665</gravity>
    <scene>
      <ambient>{light_val:.3f} {light_val:.3f} {light_val:.3f} 1</ambient>
      <background>0.12 0.14 0.17 1</background>
    </scene>
    <light type="directional" name="arena_sun">
      <pose>0 0 12 0 0 0</pose>
      <diffuse>{light_val:.3f} {light_val:.3f} {light_val:.3f} 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.25 0.15 -1.0</direction>
    </light>

{field_xml}

{objects_xml}

{robots_xml}
  </world>
</sdf>
"""


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate ABU Robocon 2027 SDF models and world")
    parser.add_argument("--seed", type=int, default=41, help="Seed profile id from config/seeds.yaml")
    parser.add_argument("--robots", choices=["none", "red", "blue", "both"], default="none")
    parser.add_argument("--step-size", type=float, default=0.002, help="Physics step size in seconds")
    parser.add_argument("--rtf", type=float, default=1.0, help="Real-time factor (0 for max speed)")
    parser.add_argument("--output", type=Path, default=ROOT / "sim" / "worlds" / "robocon2027_field.sdf")
    args = parser.parse_args()

    cfg = yaml.safe_load((ROOT / "config" / "field_v1_1.yaml").read_text(encoding="utf-8"))
    seeds = yaml.safe_load((ROOT / "config" / "seeds.yaml").read_text(encoding="utf-8"))
    seed_profile = seeds.get("seed_profiles", {}).get(args.seed, {})

    write_object_models(cfg, seed_profile)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    world_sdf = build_world_sdf(
        cfg,
        seed=args.seed,
        seed_profile=seed_profile,
        include_robots=None if args.robots == "none" else args.robots,
        physics_step=args.step_size,
        rtf=args.rtf,
    )
    args.output.write_text(world_sdf, encoding="utf-8")
    print(f"Generated object models and world SDF at {args.output} (seed={args.seed}, robots={args.robots})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
