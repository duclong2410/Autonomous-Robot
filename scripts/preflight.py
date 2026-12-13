#!/usr/bin/env python3
"""Preflight check for ABU Robocon 2027 workspace (zero system-package installs)."""

import argparse
import glob
import os
import shutil
import subprocess
import sys
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parent.parent
ROS_ROOT = Path("/opt/ros") / os.environ.get("ROS_DISTRO", "lyrical")
GZ_BIN = str(ROS_ROOT / "opt" / "gz_tools_vendor" / "bin" / "gz")
BRIDGE_BIN = str(ROS_ROOT / "lib" / "ros_gz_bridge" / "parameter_bridge")
DART_PLUGIN = str(ROS_ROOT / "opt" / "gz_physics_vendor" / "lib" / "gz-physics-9" / "engine-plugins" / "libgz-physics-dartsim-plugin.so.9")
EMPTY_WORLD = str(ROS_ROOT / "opt" / "gz_sim_vendor" / "share" / "gz" / "gz-sim" / "worlds" / "empty.sdf")


def clean_gz_env() -> dict:
    env = os.environ.copy()
    env.pop("ROS_DOMAIN_ID", None)
    return env


def check_command(name: str, path_hint: str | None = None) -> tuple[bool, str]:
    found = shutil.which(name) if path_hint is None else (path_hint if os.path.exists(path_hint) else None)
    return (found is not None, found or f"missing {name}")


def main() -> int:
    parser = argparse.ArgumentParser(description="Robocon 2027 preflight verification")
    parser.add_argument("--offline", action="store_true", help="Offline check without network")
    parser.add_argument("--skip-gz-smoke", action="store_true", help="Skip 3-iteration gz sim smoke test")
    args = parser.parse_args()

    errors = []
    info = []

    # 1. Toolchain checks
    for label, cmd, hint in [
        ("g++", "g++", None),
        ("cmake", "cmake", None),
        ("colcon", "colcon", None),
        ("pkg-config", "pkg-config", None),
        ("gz", "gz", GZ_BIN),
        ("parameter_bridge", "parameter_bridge", BRIDGE_BIN),
        ("dartsim_physics", "dartsim", DART_PLUGIN),
    ]:
        ok, detail = check_command(cmd, hint)
        if ok:
            info.append(f"[OK] {label}: {detail}")
        else:
            errors.append(f"[FAIL] {label}: {detail}")

    # 2. pkg-config C++ libraries
    pkg_env = os.environ.copy()
    gz_pc_dirs = sorted(glob.glob(str(ROS_ROOT / "opt" / "gz_*_vendor" / "lib" / "pkgconfig")))
    cur_pc = pkg_env.get("PKG_CONFIG_PATH", "")
    pkg_env["PKG_CONFIG_PATH"] = ":".join(gz_pc_dirs + ([cur_pc] if cur_pc else []))
    for pkg in ("gz-transport", "gz-msgs", "gz-math", "eigen3", "yaml-cpp", "opencv4"):
        res = subprocess.run(["pkg-config", "--modversion", pkg], env=pkg_env, capture_output=True, text=True)
        if res.returncode == 0:
            info.append(f"[OK] pkg-config {pkg}: {res.stdout.strip()}")
        else:
            errors.append(f"[FAIL] pkg-config {pkg}: not found")

    # 3. ROS 2 Lyrical C++ headers
    for hdr in (
        str(ROS_ROOT / "include/rclcpp/rclcpp/rclcpp.hpp"),
        str(ROS_ROOT / "include/tf2_ros/tf2_ros/transform_broadcaster.hpp"),
        str(ROS_ROOT / "include/sensor_msgs/sensor_msgs/msg/laser_scan.hpp"),
        str(ROS_ROOT / "include/nav_msgs/nav_msgs/msg/occupancy_grid.hpp"),
        str(ROS_ROOT / "include/vision_msgs/vision_msgs/msg/detection3_d_array.hpp"),
    ):
        if os.path.exists(hdr):
            info.append(f"[OK] header: {os.path.basename(hdr)}")
        else:
            errors.append(f"[FAIL] header missing: {hdr}")

    # 4. Python 3.14 modules
    for mod in ("cv2", "numpy", "scipy", "yaml", "PIL", "pytest"):
        try:
            m = __import__(mod)
            info.append(f"[OK] python {mod}: {getattr(m, '__version__', 'ok')}")
        except Exception as exc:
            errors.append(f"[FAIL] python {mod}: {exc}")

    # 5. Config YAML checks
    required_configs = [
        "config/field_v1_1.yaml",
        "config/rules_v1_1.yaml",
        "config/robots.yaml",
        "config/bridges_red.yaml",
        "config/bridges_blue.yaml",
        "config/seeds.yaml",
    ]
    for rel in required_configs:
        p = ROOT / rel
        if not p.exists():
            errors.append(f"[FAIL] missing config: {rel}")
            continue
        try:
            data = yaml.safe_load(p.read_text(encoding="utf-8"))
            if not isinstance(data, dict):
                errors.append(f"[FAIL] invalid YAML mapping: {rel}")
            else:
                info.append(f"[OK] config: {rel}")
        except Exception as exc:
            errors.append(f"[FAIL] YAML parse error in {rel}: {exc}")

    # 6. Headless Gazebo DARTsim physics smoke test
    if not args.skip_gz_smoke and os.path.exists(GZ_BIN):
        import signal
        cmd = [
            GZ_BIN, "sim", "-s", "-r",
            "--physics-engine", DART_PLUGIN,
            EMPTY_WORLD,
        ]
        gz_proc = None
        try:
            gz_proc = subprocess.Popen(cmd, env=clean_gz_env(), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
            res = subprocess.run([GZ_BIN, "topic", "-e", "-t", "/world/empty/clock", "-n", "1"], env=clean_gz_env(), capture_output=True, text=True, timeout=15)
            if res.returncode == 0 and "sec:" in res.stdout:
                info.append("[OK] gz sim DARTsim headless smoke test (clock tick verified)")
            else:
                errors.append(f"[FAIL] gz sim DARTsim clock check failed: {res.stderr[-200:]}")
        except subprocess.TimeoutExpired:
            errors.append("[FAIL] gz sim DARTsim smoke test timed out")
        finally:
            if gz_proc is not None and gz_proc.poll() is None:
                try:
                    os.killpg(os.getpgid(gz_proc.pid), signal.SIGKILL)
                except ProcessLookupError:
                    pass

    # Report rendering vendor status transparently
    ogre_vendor = ROS_ROOT / "opt" / "gz_ogre_next_vendor"
    if ogre_vendor.exists():
        info.append(f"[OK] gz_ogre_next_vendor present: {ogre_vendor}")
    else:
        info.append("[INFO] gz_ogre_next_vendor absent -> using robocon_sim_sensors raytracer (DARTsim physics stays in Gazebo)")

    for line in info:
        print(line)
    for line in errors:
        print(line, file=sys.stderr)

    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
