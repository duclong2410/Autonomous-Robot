#!/usr/bin/env python3
"""Supervisor launching Gazebo Jetty DART, robocon_sim_sensors,
robocon_judge_node, isolated ros_gz_bridge instances, and autonomous TR/BR C++ nodes."""

import argparse
import glob
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
ROS_ROOT = Path("/opt/ros") / os.environ.get("ROS_DISTRO", "lyrical")
GZ_BIN = str(ROS_ROOT / "opt" / "gz_tools_vendor" / "bin" / "gz")
DART_PLUGIN = str(ROS_ROOT / "opt" / "gz_physics_vendor" / "lib" / "gz-physics-9" / "engine-plugins" / "libgz-physics-dartsim-plugin.so.9")
BRIDGE_BIN = str(ROS_ROOT / "lib" / "ros_gz_bridge" / "parameter_bridge")


def clean_gz_env(extra_ld: list[str] | None = None) -> dict:
    env = os.environ.copy()
    env.pop("ROS_DOMAIN_ID", None)
    env["GZ_SIM_RESOURCE_PATH"] = str(ROOT / "sim" / "models")
    gz_libs = sorted(glob.glob(str(ROS_ROOT / "opt" / "gz_*_vendor" / "lib")))
    ld_parts = (extra_ld or []) + gz_libs + [str(ROS_ROOT / "lib" / "x86_64-linux-gnu"), str(ROS_ROOT / "lib")]
    cur_ld = env.get("LD_LIBRARY_PATH", "")
    env["LD_LIBRARY_PATH"] = ":".join([p for p in ld_parts if os.path.isdir(p)] + ([cur_ld] if cur_ld else []))
    return env


def active_install_base() -> Path:
    env_base = os.environ.get("ROBOCON_INSTALL_BASE")
    if env_base:
        p = Path(env_base)
        return p if p.is_absolute() else (ROOT / p)
    for base in (ROOT / "verify-install", ROOT / "install"):
        if (base / "robocon_mission" / "lib" / "robocon_mission" / "tr_node").exists():
            return base
    raise FileNotFoundError("Neither verify-install nor install contains built robocon binaries")


def ros_env(domain_id: int, lib_dirs: list[str] | None = None) -> dict:
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = str(domain_id)
    env["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    ros_libs = sorted(glob.glob(str(ROS_ROOT / "opt" / "gz_*_vendor" / "lib"))) + [
        str(ROS_ROOT / "lib" / "x86_64-linux-gnu"),
        str(ROS_ROOT / "lib"),
    ]
    extra = (lib_dirs or []) + [p for p in ros_libs if os.path.isdir(p)]
    cur_ld = env.get("LD_LIBRARY_PATH", "")
    env["LD_LIBRARY_PATH"] = ":".join(extra + ([cur_ld] if cur_ld else []))
    cur_ament = env.get("AMENT_PREFIX_PATH", "")
    base = active_install_base()
    ament_parts = [str(base / p) for p in ("robocon_core", "robocon_judge", "robocon_control",
                                            "robocon_vision", "robocon_slam", "robocon_nav",
                                            "robocon_mission") if (base / p).exists()] + [str(ROS_ROOT)]
    env["AMENT_PREFIX_PATH"] = ":".join(ament_parts + ([cur_ament] if cur_ament else []))
    return env


def bridge_args(mapping_list: list[dict]) -> tuple[list[str], list[str]]:
    topics = []
    remaps = []
    for m in mapping_list:
        topics.append(f"{m['gz_topic']}@{m['ros_type']}{m['direction']}{m['gz_type']}")
        if m["gz_topic"] != m["ros_topic"]:
            remaps.extend(["-r", f"{m['gz_topic']}:={m['ros_topic']}"])
    return topics, remaps


def find_bin(pkg: str, exe: str) -> str:
    cand = active_install_base() / pkg / "lib" / pkg / exe
    if cand.exists():
        return str(cand)
    raise FileNotFoundError(f"Executable {pkg}/{exe} not found under {active_install_base()}")


def find_lib_dirs() -> list[str]:
    dirs = []
    base = active_install_base()
    for pkg in ("robocon_core", "robocon_judge", "robocon_control", "robocon_vision",
                "robocon_slam", "robocon_nav", "robocon_mission"):
        ld = base / pkg / "lib"
        if ld.exists():
            dirs.append(str(ld))
    return dirs


def main() -> int:
    parser = argparse.ArgumentParser(description="Run ABU Robocon 2027 autonomous simulation match")
    parser.add_argument("--team", choices=["red", "blue"], default="red")
    parser.add_argument("--field", choices=["official", "legacy"], default="official")
    parser.add_argument("--robots", choices=["red", "blue", "both", "team"], default="team")
    parser.add_argument("--scenario", choices=["solo", "opponent_shared", "opponent_flip", "opponent_mustika"], default="solo")
    parser.add_argument("--seconds", type=float, default=180.0)
    parser.add_argument("--seed", type=int, default=41)
    parser.add_argument("--target-towers", type=int, default=2)
    parser.add_argument("--disable-mustika", action="store_true")
    parser.add_argument("--no-judge", action="store_true")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--video", action="store_true")
    parser.add_argument("--wall-timeout", type=float, default=240.0)
    parser.add_argument("--rtf", type=float, default=1.0)
    parser.add_argument("--output", type=Path, default=ROOT / "artifacts" / "match_run")
    parser.add_argument("--stack-mode", action="store_true")
    parser.add_argument("--hold", choices=["none", "tr", "br"], default="none")
    parser.add_argument("--tr-yield", type=float, default=7.5)
    parser.add_argument("--tr-pose", default="")
    parser.add_argument("--br-pose", default="")
    parser.add_argument("--br-start", choices=["ramp", "observe"], default="ramp")
    parser.add_argument("--br-spot", type=int, choices=[0, 1], default=0)
    parser.add_argument("--fixture", choices=["none", "g3_stack"], default="none")
    parser.add_argument("--sky-layout", choices=["v11", "competition_ws"], default="v11")
    parser.add_argument("--sky-visual", choices=["yellow", "bicolor"], default="yellow")
    args = parser.parse_args()

    args.output.mkdir(parents=True, exist_ok=True)
    world_sdf = args.output / "world.sdf"
    robots_opt = args.team if args.robots == "team" else args.robots
    if args.field == "official":
        gen_cmd = [
            sys.executable, str(ROOT / "scripts" / "generate_official_world.py"),
            "--robots", robots_opt,
            "--rtf", str(args.rtf),
            "--sky-layout", args.sky_layout,
            "--sky-visual", args.sky_visual,
            "--output", str(world_sdf),
        ]
        if not args.disable_mustika:
            gen_cmd.append("--with-mustika")
        if args.headless:
            gen_cmd.append("--headless")
        if args.tr_pose:
            gen_cmd.extend(["--tr-pose", args.tr_pose])
        if args.br_pose:
            gen_cmd.extend(["--br-pose", args.br_pose])
        if args.fixture != "none":
            gen_cmd.extend(["--fixture", args.fixture])
    else:
        gen_cmd = [
            sys.executable, str(ROOT / "scripts" / "generate_world.py"),
            "--seed", str(args.seed),
            "--robots", robots_opt,
            "--rtf", str(args.rtf),
            "--output", str(world_sdf),
        ]
    subprocess.run(gen_cmd, check=True)
    subprocess.run([sys.executable, str(ROOT / "scripts" / "generate_robots.py")], check=True)

    seeds_cfg = yaml.safe_load((ROOT / "config" / "seeds.yaml").read_text(encoding="utf-8"))
    seed_prof = seeds_cfg.get("seed_profiles", {}).get(args.seed, {})
    bridges_cfg = yaml.safe_load((ROOT / "config" / f"bridges_{args.team}.yaml").read_text(encoding="utf-8"))

    lib_dirs = find_lib_dirs()
    gz_env = clean_gz_env(lib_dirs)

    procs: list[subprocess.Popen] = []
    previous_sigterm = signal.getsignal(signal.SIGTERM)

    def interrupt_match(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt_match)
    try:
        # 1. Gazebo Jetty (ODE on official arena; DART on legacy custom world)
        gz_log = open(args.output / "gz.log", "w")
        gz_cmd = [GZ_BIN, "sim"] + (["-s"] if args.headless else [])
        if args.field != "official":
            gz_cmd += ["--physics-engine", DART_PLUGIN]
        gz_cmd.append(str(world_sdf))
        procs.append(subprocess.Popen(gz_cmd, env=gz_env, stdout=gz_log, stderr=subprocess.STDOUT, start_new_session=True))
        time.sleep(3.0)

        # 2. Synthetic sensors ONLY for legacy world; official mode uses genuine Gazebo gpu_lidar & rgbd_camera
        if args.field != "official":
            sens_log = open(args.output / "sim_sensors.log", "w")
            sens_cmd = [
                find_bin("robocon_judge", "robocon_sim_sensors"),
                "--world", "robocon2027",
                "--team", args.team,
                "--seed", str(args.seed),
                "--ambient", str(seed_prof.get("ambient_scale", 1.0)),
                "--noise", str(seed_prof.get("sensor_noise_scale", 1.0)),
                "--rate", "10",
            ]
            if args.video:
                sens_cmd.extend(["--video-out", str(args.output / "match_demo.avi")])
            procs.append(subprocess.Popen(sens_cmd, env=gz_env, stdout=sens_log, stderr=subprocess.STDOUT, start_new_session=True))

        # 3. Optional local Practice Judge (never used in remote competition client)
        judge_proc = None
        if not args.no_judge:
            judge_log = open(args.output / "judge.log", "w")
            judge_cmd = [
                find_bin("robocon_judge", "robocon_judge_node"),
                "--world", "robocon2027",
                "--output", str(args.output),
                "--duration", str(args.seconds),
                "--field-yaml", str(ROOT / "config" / "field_v1_1.yaml"),
            ]
            judge_proc = subprocess.Popen(judge_cmd, env=gz_env, stdout=judge_log, stderr=subprocess.STDOUT, start_new_session=True)
            procs.append(judge_proc)

        # 4. Isolated ros_gz_bridge instances (Rule 11.11)
        for role_key in ("tr", "br"):
            rcfg = bridges_cfg[role_key]
            t_args, r_args = bridge_args(rcfg["mappings"])
            pb_cmd = [BRIDGE_BIN] + t_args
            if r_args:
                pb_cmd += ["--ros-args"] + r_args
            pb_log = open(args.output / f"bridge_{role_key}.log", "w")
            procs.append(subprocess.Popen(
                pb_cmd, env=ros_env(rcfg["ros_domain_id"], lib_dirs), stdout=pb_log, stderr=subprocess.STDOUT, start_new_session=True
            ))

        time.sleep(1.5)

        # 5. Isolated TR and BR autonomous nodes
        tr_cfg = bridges_cfg["tr"]
        br_cfg = bridges_cfg["br"]
        tr_cmd = [
            find_bin("robocon_mission", "tr_node"),
            "--ros-args",
            "-p", f"team:={args.team}",
            "-p", f"match_duration:={args.seconds}",
            "-p", f"target_towers:={args.target_towers}",
            "-p", f"enable_mustika:={'false' if args.disable_mustika else 'true'}",
        ]
        if args.stack_mode:
            tr_cmd.extend(["-p", "stack_mode:=true"])
        tr_cmd.extend(["-p", f"sky_layout:={args.sky_layout}"])
        if args.tr_yield != 7.5:
            tr_cmd.extend(["-p", f"start_yield:={args.tr_yield}"])
        if args.hold == "tr":
            tr_cmd.extend(["-p", "auto_start:=false"])
        if args.tr_pose:
            tx, ty, tyaw = [v.strip() for v in args.tr_pose.split(",")]
            tr_cmd.extend(["-p", f"init_x:={tx}", "-p", f"init_y:={ty}", "-p", f"init_yaw:={tyaw}"])
        br_cmd = [
            find_bin("robocon_mission", "br_node"),
            "--ros-args",
            "-p", f"team:={args.team}",
            "-p", f"match_duration:={args.seconds}",
            "-p", f"target_towers:={args.target_towers}",
            "-p", f"enable_mustika:={'false' if args.disable_mustika else 'true'}",
        ]
        if args.stack_mode:
            br_cmd.extend(["-p", "stack_mode:=true"])
        br_cmd.extend(["-p", "sky_roll_sign:=-1"])
        if args.br_start != "ramp":
            br_cmd.extend(["-p", f"start_phase:={args.br_start}"])
        if args.br_spot != 0:
            br_cmd.extend(["-p", f"start_spot:={args.br_spot}"])
        if args.hold == "br":
            br_cmd.extend(["-p", "auto_start:=false"])
        if args.br_pose:
            bx, by, byaw = [v.strip() for v in args.br_pose.split(",")]
            br_cmd.extend(["-p", f"init_x:={bx}", "-p", f"init_y:={by}", "-p", f"init_yaw:={byaw}"])
        procs.append(subprocess.Popen(
            tr_cmd, env=ros_env(tr_cfg["ros_domain_id"], lib_dirs),
            stdout=open(args.output / "tr_node.log", "w"), stderr=subprocess.STDOUT, start_new_session=True
        ))
        procs.append(subprocess.Popen(
            br_cmd, env=ros_env(br_cfg["ros_domain_id"], lib_dirs),
            stdout=open(args.output / "br_node.log", "w"), stderr=subprocess.STDOUT, start_new_session=True
        ))

        # Allow ROS nodes/bridges to finish graph discovery before starting synchronized match clock
        time.sleep(2.5)
        for attempt in range(5):
            unpause = subprocess.run(
                [GZ_BIN, "service", "-s", "/world/robocon2027/control",
                 "--reqtype", "gz.msgs.WorldControl", "--reptype", "gz.msgs.Boolean",
                 "--timeout", "3000", "--req", "pause: false"],
                env=gz_env, capture_output=True, text=True
            )
            if unpause.returncode == 0 and "true" in unpause.stdout.lower():
                break
            if attempt == 4:
                raise RuntimeError(f"Failed to unpause robocon2027 world: {unpause.stdout} {unpause.stderr}")
            time.sleep(0.5)

        t0 = time.monotonic()
        while True:
            if judge_proc is not None and judge_proc.poll() is not None:
                break
            if time.monotonic() - t0 > args.wall_timeout:
                if judge_proc is not None:
                    print(f"Wall timeout ({args.wall_timeout}s) exceeded; stopping match.", file=sys.stderr)
                break
            time.sleep(0.25)

    except KeyboardInterrupt:
        print("Match interrupted; stopping simulation processes.", file=sys.stderr)
        return 130
    finally:
        for p in reversed(procs):
            if p.poll() is None:
                try:
                    os.killpg(os.getpgid(p.pid), signal.SIGTERM)
                except ProcessLookupError:
                    pass
        time.sleep(0.5)
        for p in reversed(procs):
            if p.poll() is None:
                try:
                    os.killpg(os.getpgid(p.pid), signal.SIGKILL)
                except ProcessLookupError:
                    pass
        for p in procs:
            p.wait()
        signal.signal(signal.SIGTERM, previous_sigterm)

    if args.no_judge:
        return 0
    score_path = args.output / "score.json"
    if not score_path.exists():
        print("ERROR: judge did not produce score.json", file=sys.stderr)
        return 1
    score = json.loads(score_path.read_text(encoding="utf-8"))
    print(json.dumps(score, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
