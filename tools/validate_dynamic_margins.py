#!/usr/bin/env python3
"""Run fixed-route UAST trials at chosen obstacle speeds and phases.

Each run is stopped after a fixed amount of simulation time, so trajectories
can be compared even when real-time factor varies.  Obstacle phase is anchored
to simulation zero by move_dynamic_obstacles when DYNAMIC_PHASE is exported.
"""

import argparse
import csv
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path


REPO = Path(__file__).resolve().parent.parent
OUTPUTS = REPO.parent
WORK_HOME = OUTPUTS.parent / "work" / "home"
ENV_SH = OUTPUTS / "env.sh"
KEEP_FILES = (
    "summary.json",
    "contacts.jsonl",
    "flight.csv",
    "drone_sim.log",
    "drone_follower.log",
    "drone_target_range.log",
    "drone_target.log",
    "monitor.log",
    "contact_bridge.log",
    "drone_ego_bridge.log",
    "drone_planner.log",
)


def log(message):
    print(f"[{time.strftime('%H:%M:%S')}] {message}", flush=True)


def simulator_processes():
    try:
        output = subprocess.run(
            ["pgrep", "-af",
             r"ign gazebo|run_dynamic\.sh|flight_velocity|target_follower|fastlivo_mapping"],
            capture_output=True, text=True, check=False,
        ).stdout
    except FileNotFoundError:
        return []
    return [line for line in output.splitlines()
            if "validate_dynamic_margins" not in line]


def last_sim_seconds(flight_csv):
    try:
        raw = flight_csv.read_bytes()
        if len(raw) < 20:
            return None
        lines = raw[-4096:].decode("utf-8", "ignore").strip().splitlines()
        row = next(csv.reader([lines[-1]]))
        return float(row[0])
    except (OSError, ValueError, StopIteration, IndexError):
        return None


def find_log_dir(driver_log, started):
    """Prefer the path the launcher printed; fall back to a new patrol dir."""
    try:
        text = driver_log.read_text(errors="ignore")
    except OSError:
        text = ""
    match = re.search(r"^Logs:\s*(\S+)", text, re.M)
    if match:
        candidate = Path(match.group(1))
        if candidate.is_dir():
            return candidate
    before = {path for path in (REPO / "log").glob("patrol-*") if path.stat().st_mtime < started - 0.5}
    fresh = [path for path in (REPO / "log").glob("patrol-*") if path not in before]
    return max(fresh, key=lambda path: path.stat().st_mtime) if fresh else None


def stop_run(process, grace=35):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=grace)
        return True
    except subprocess.TimeoutExpired:
        log("graceful SIGINT timed out; sending SIGTERM")
        process.terminate()
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)
        return False


def archive(log_dir, dest):
    dest.mkdir(parents=True, exist_ok=True)
    copied = []
    for name in KEEP_FILES:
        source = log_dir / name
        if source.is_file():
            shutil.copy2(source, dest / name)
            copied.append(name)
    return copied


def run_one(tag_dir, phase, speed, repeat, args):
    name = f"p{phase:g}_s{speed:g}_r{repeat}"
    run_dir = tag_dir / "runs" / name
    run_dir.mkdir(parents=True, exist_ok=True)
    driver_log = run_dir / "driver.log"

    leftovers = simulator_processes()
    if leftovers:
        raise RuntimeError("simulation already active:\n" + "\n".join(leftovers))
    if args.dry_run:
        log(f"DRY RUN {name}: DYNAMIC_PHASE={phase:g} DYNAMIC_SPEED_SCALE={speed:g} "
            f"sim={args.sim_seconds:g}s")
        return None

    env = os.environ.copy()
    env.update(
        DISPLAY=":0",
        XAUTHORITY="/run/user/1000/gdm/Xauthority",
        DYNAMIC_PHASE=f"{phase:g}",
        DYNAMIC_SPEED_SCALE=f"{speed:g}",
        DYNAMIC_MODE=args.mode,
        TARGET_SPEED=f"{args.target_speed:g}",
        PLANNER="uast",
        FASTLIVO_RVIZ="0",
        SHOW_DETECTION="1",
        SAVE_DETECTION="1" if args.save_detection else "0",
    )
    command = [
        "bash", "-c",
        'set -e; source "$1"; export HOME="$2" FASTLIVO_RVIZ=0 SHOW_DETECTION=1; '
        'export DYNAMIC_PHASE="$3" DYNAMIC_SPEED_SCALE="$4" '
        'DYNAMIC_MODE="$5"; export PLANNER=uast; exec ./run_dynamic.sh',
        "--", str(ENV_SH), str(WORK_HOME), f"{phase:g}", f"{speed:g}", args.mode,
    ]
    started_wall = time.time()
    started = time.monotonic()
    with driver_log.open("w") as stream:
        process = subprocess.Popen(
            command, cwd=REPO, env=env, stdout=stream, stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        log(f"START {name} pid={process.pid} phase={phase:g} speed={speed:g} mode={args.mode}")
        log_dir = None
        sim_end = None
        reason = "driver_error"
        try:
            while True:
                if process.poll() is not None:
                    reason = "driver_error" if log_dir is None else "natural_exit"
                    break
                if log_dir is None:
                    log_dir = find_log_dir(driver_log, started_wall)
                if log_dir is not None:
                    sim_end = last_sim_seconds(log_dir / "flight.csv")
                    if sim_end is not None and sim_end >= args.sim_seconds:
                        reason = "sim_target"
                        break
                if time.monotonic() - started > args.wall_timeout:
                    reason = "wall_timeout"
                    break
                time.sleep(0.5)
            cleaned = stop_run(process)
            if reason == "sim_target" and not cleaned:
                reason = "forced_stop"
        except BaseException:
            stop_run(process)
            raise

    # Give the monitor and the launcher a moment to flush/exit, then wait for
    # the simulator processes started by this run to finish.
    deadline = time.monotonic() + 40
    while time.monotonic() < deadline and simulator_processes():
        time.sleep(0.5)
    if log_dir is None:
        log_dir = find_log_dir(driver_log, started_wall)
    if log_dir is not None:
        sim_end = last_sim_seconds(log_dir / "flight.csv") or sim_end
    copied = archive(log_dir, run_dir) if log_dir is not None else []
    record = {
        "name": name,
        "phase": phase,
        "speed": speed,
        "repeat": repeat,
        "mode": args.mode,
        "target_speed": args.target_speed,
        "log_dir": str(log_dir) if log_dir is not None else None,
        "driver_log": str(driver_log),
        "archived": copied,
        "sim_end": sim_end,
        "wall_seconds": round(time.time() - started_wall, 2),
        "stop_reason": reason,
    }
    phase_line = None
    if log_dir is not None:
        sim_log = log_dir / "drone_sim.log"
        if sim_log.is_file():
            text = sim_log.read_text(errors="ignore")
            match = re.search(r"move_dynamic_obstacles.*?phase=([0-9.]+), epoch=(\w+)", text)
            if match:
                phase_line = {"phase": float(match.group(1)), "epoch": match.group(2)}
    record["mover_phase_log"] = phase_line
    log(f"DONE {name}: sim_end={sim_end} wall={record['wall_seconds']}s "
        f"reason={reason} mover_phase={phase_line}")
    return record


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tag", required=True, help="directory name under outputs/margin-validation")
    parser.add_argument("--phases", nargs="+", type=float, default=[0.0, 0.5, 1.0, 1.5])
    parser.add_argument("--speeds", nargs="+", type=float, default=[0.6, 0.85, 1.1])
    parser.add_argument("--sim-seconds", type=float, default=45.0)
    parser.add_argument("--wall-timeout", type=float, default=150.0)
    parser.add_argument("--repeat", type=int, default=1)
    parser.add_argument("--mode", choices=("patrol", "block"), default="patrol")
    parser.add_argument("--target-speed", type=float, default=1.10,
                        help="pace passed to move_office_target (0.5-2.5)")
    parser.add_argument("--save-detection", action="store_true",
                        help="keep raw /camera frames under the run log directory")
    parser.add_argument("--out-root", type=Path, default=OUTPUTS / "margin-validation")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error("--repeat must be positive")
    if not ENV_SH.is_file():
        parser.error(f"missing {ENV_SH}")
    tag_dir = args.out_root / args.tag
    tag_dir.mkdir(parents=True, exist_ok=True)
    manifest_path = tag_dir / "manifest.json"
    manifest = {
        "tag": args.tag,
        "started": time.strftime("%Y-%m-%d %H:%M:%S"),
        "sim_seconds": args.sim_seconds,
        "mode": args.mode,
        "target_speed": args.target_speed,
        "phases": args.phases,
        "speeds": args.speeds,
        "repeat": args.repeat,
        "runs": [],
    }
    for speed in args.speeds:
        for phase in args.phases:
            for repeat in range(1, args.repeat + 1):
                record = run_one(tag_dir, phase, speed, repeat, args)
                if record is not None:
                    manifest["runs"].append(record)
                    temp = manifest_path.with_suffix(".tmp")
                    temp.write_text(json.dumps(manifest, indent=2))
                    temp.replace(manifest_path)
    manifest["finished"] = time.strftime("%Y-%m-%d %H:%M:%S")
    temp = manifest_path.with_suffix(".tmp")
    temp.write_text(json.dumps(manifest, indent=2))
    temp.replace(manifest_path)
    log(f"manifest: {manifest_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
