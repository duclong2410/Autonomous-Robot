"""Independent geometry & Rulebook V1.1 oracle tests for generated SDF and YAML configs."""

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml


ROOT = Path(__file__).resolve().parent.parent


def parse_pose(pose_text: str) -> list[float]:
    return [float(x) for x in pose_text.strip().split()]


def test_config_yaml_and_sdf_oracle():
    field = yaml.safe_load((ROOT / "config" / "field_v1_1.yaml").read_text(encoding="utf-8"))
    world_path = ROOT / "sim" / "worlds" / "robocon2027_field.sdf"
    assert world_path.exists(), "Generated field SDF missing"

    tree = ET.parse(world_path)
    root = tree.getroot()
    world = root.find("world")
    assert world is not None

    # Count includes independently
    includes = world.findall("include")
    earth_red = [i for i in includes if i.findtext("name", "").startswith("earth_red_")]
    earth_blue = [i for i in includes if i.findtext("name", "").startswith("earth_blue_")]
    sky_blocks = [i for i in includes if i.findtext("name", "").startswith("sky_")]
    mustikas = [i for i in includes if i.findtext("name", "").startswith("mustika_")]

    assert len(earth_red) == 20
    assert len(earth_blue) == 20
    assert len(sky_blocks) == 12
    assert len(mustikas) == 1

    # Verify Earth Blocks lie inside Storage Areas (Red x in [-5.5,-3.5], y in [4.5,5.5])
    for inc in earth_red:
        x, y, z, *_ = parse_pose(inc.findtext("pose"))
        assert -5.5 + 0.175 - 1e-3 <= x <= -3.5 - 0.175 + 1e-3
        assert 4.5 + 0.175 - 1e-3 <= y <= 5.5 - 0.175 + 1e-3
        assert abs(z - 0.176) < 0.01 or abs(z - 0.526) < 0.01

    # Verify Sky Blocks follow Figure 4 mirror-symmetric alternating chessboard (12 blocks, center empty)
    expected_sky_xy = {
        (-0.4, -3.85), (0.0, -3.85), (0.4, -3.85),
        (-0.2, -4.05), (0.2, -4.05),
        (-0.4, -4.25), (0.4, -4.25),
        (-0.2, -4.45), (0.2, -4.45),
        (-0.4, -4.65), (0.0, -4.65), (0.4, -4.65),
    }
    actual_sky_xy = set()
    for inc in sky_blocks:
        x, y, z, *_ = parse_pose(inc.findtext("pose"))
        assert abs(z - 0.101) < 0.005
        actual_sky_xy.add((round(x, 2), round(y, 2)))
    assert actual_sky_xy == expected_sky_xy

    # Verify Mustika initial position on Mustika Pillar (0, 4.25, ~0.507)
    mx, my, mz, *_ = parse_pose(mustikas[0].findtext("pose"))
    assert abs(mx - 0.0) <= 1e-3
    assert abs(my - 4.250) <= 1e-3
    assert abs(mz - 0.507) <= 0.005

    # Verify static field links against independent Appendix V1.1 dimensions (<= 1 mm)
    fmodel = world.find("./model[@name='robocon2027_field']")
    assert fmodel is not None
    links = {vis.attrib["name"]: vis for vis in fmodel.findall("./link/visual")}

    spot_ids = [k for k in links if k.startswith("spot_") and k.endswith("_vis")]
    assert len(spot_ids) == 10

    expected_spots = {
        "spot_L1_RED_S_vis": (-2.720, -2.720, 0.6005),
        "spot_L1_RED_N_vis": (-2.720, 2.720, 0.6005),
        "spot_L1_SHR_S_vis": (0.000, -2.720, 0.6005),
        "spot_L1_SHR_N_vis": (0.000, 2.720, 0.6005),
        "spot_L1_BLU_S_vis": (2.720, -2.720, 0.6005),
        "spot_L1_BLU_N_vis": (2.720, 2.720, 0.6005),
        "spot_L2_SW_vis": (-1.250, -1.250, 0.9005),
        "spot_L2_NW_vis": (-1.250, 1.250, 0.9005),
        "spot_L2_SE_vis": (1.250, -1.250, 0.9005),
        "spot_L2_NE_vis": (1.250, 1.250, 0.9005),
    }
    for sname, (ex, ey, ez) in expected_spots.items():
        px, py, pz, *_ = parse_pose(links[sname].findtext("pose"))
        assert abs(px - ex) <= 1e-3
        assert abs(py - ey) <= 1e-3
        assert abs(pz - ez) <= 1e-3

    # Verify Transfer, Ramp, and L2 heights
    rx, ry, rz, *_ = parse_pose(links["red_transfer_vis"].findtext("pose"))
    assert abs(rx - (-3.500)) <= 1e-3
    assert abs(ry - (-1.300)) <= 1e-3
    assert abs(rz - 0.575) <= 1e-3

    l2x, l2y, l2z, *_ = parse_pose(links["l2_platform_vis"].findtext("pose"))
    assert abs(l2x) <= 1e-3 and abs(l2y) <= 1e-3 and abs(l2z - 0.750) <= 1e-3

    # Verify RGB table from Section 14
    assert field["field"]["red_side"]["transfer_color_rgb"] == [245, 170, 60]
    assert field["field"]["blue_side"]["transfer_color_rgb"] == [60, 170, 245]
    assert field["field"]["building_spots"]["color_rgb"] == [40, 100, 50]
    assert field["field"]["pillars"]["central_pillar"]["color_rgb"] == [100, 62, 0]
