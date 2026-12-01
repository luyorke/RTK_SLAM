#!/usr/bin/env python3
"""Replay one ROS 2 sensor bag through one FAST-LIO front end and the benchmark back ends."""

import argparse
from collections import Counter
import csv
import hashlib
import importlib
import json
import os
from pathlib import Path
import signal
import sqlite3
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix
import numpy as np
import rclpy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import NavSatFix
import yaml


ROOT = Path(__file__).resolve().parents[1]
METHODS = {
    "proposed": {},
    "fix_only": {"use_float": False},
    "lio_rtk_initialized": {"enable_rtk": False, "enable_loop_closure": False},
    "naive_rtk": {"enable_lever_arm": False, "enable_outlier_gating": False,
                  "enable_loop_closure": False},
}


def sha256(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(4 * 1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def git(path, *args):
    return subprocess.check_output(["git", "-C", str(path), *args])


def executable(package, name):
    return Path(get_package_prefix(package)) / "lib" / package / name


def stop_process(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=180)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
            raise RuntimeError(f"Timed out finalizing {process.args[0]}")


def sensor_topics(cfg):
    front = cfg["fast_lio"]["ros__parameters"].get("common", {})
    backend = cfg["rtk_slam_backend"]["ros__parameters"].get("topics", {})
    return (front.get("lid_topic", "/livox/lidar"), front.get("imu_topic", "/livox/imu"),
            backend.get("gnss_fix", "/gnss/fix"), backend.get("lio_odom", "/lio/odom"))


def replay(args, cfg, frontend, backend, manifest):
    output = args.out
    processes = []
    rclpy.init()
    monitor = rclpy.create_node("rtk_benchmark_monitor")

    def start(cmd, logfile):
        with logfile.open("w") as log:
            proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(proc)
        return proc

    def check_nodes():
        for proc in nodes:
            if proc.poll() is not None:
                raise RuntimeError(f"{proc.args[0]} exited {proc.returncode}; see {output}")

    try:
        if any(n != monitor.get_name() for n in monitor.get_node_names()):
            raise RuntimeError("Use a free ROS_DOMAIN_ID for this replay")
        front_cfg = output / "front.yaml"
        front_params = cfg["fast_lio"]["ros__parameters"]
        lidar, imu, gnss, odom = sensor_topics(cfg)
        front_params["use_sim_time"] = True
        front_cfg.write_text(yaml.safe_dump({"fast_lio": cfg["fast_lio"]}))
        start([frontend, "--ros-args", "-r", "__node:=fast_lio", "--params-file", front_cfg],
              output / "front.log")
        for method in args.methods:
            run = output / method
            run.mkdir()
            name = "backend_" + method
            params = dict(cfg["rtk_slam_backend"]["ros__parameters"])
            params.update(use_sim_time=True, output={"dir": str(run)})
            params["backend"] = {**params["backend"], **METHODS[method]}
            config = run / "params.yaml"
            config.write_text(yaml.safe_dump({name: {"ros__parameters": params}}))
            cmd = [backend, "--ros-args", "-r", "__node:=" + name, "--params-file", config]
            for topic in ["/tf", "/rtk_slam/odom_global", "/rtk_slam/map_cloud",
                          "/rtk_slam/export_trajectory"]:
                cmd += ["-r", f"{topic}:=/{method}{topic}"]
            start(cmd, run / "node.log")
        nodes = processes.copy()
        deadline = time.monotonic() + 45
        while (monitor.count_subscribers(gnss) < len(args.methods) or
               monitor.count_subscribers(lidar) < 1 or
               monitor.count_subscribers(imu) < 1 or
               monitor.count_subscribers(odom) < len(args.methods)):
            check_nodes()
            if time.monotonic() > deadline:
                raise RuntimeError("Sensor subscriptions did not become ready")
            rclpy.spin_once(monitor, timeout_sec=0.2)

        cmd = ["ros2", "bag", "play", str(args.bag), "--clock", "100", "--rate", str(args.rate),
               "--delay", "2", "--topics", lidar, imu, gnss]
        manifest["play_command"] = cmd
        (output / "manifest.json").write_text(json.dumps(manifest, indent=2))
        player = start(cmd, output / "bag.log")
        while player.poll() is None:
            check_nodes()
            time.sleep(1)
        if player.returncode:
            raise RuntimeError(f"rosbag2 exited {player.returncode}")
        # Wait for queued callbacks before final LM. Trajectory endpoints and counts
        # are checked below against the recording, including the tail after the last checkpoint.
        last_sizes = None
        stable_since = time.monotonic()
        deadline = stable_since + 90
        while time.monotonic() - stable_since < 4:
            check_nodes()
            files = [output / m / "traj_online.txt" for m in args.methods]
            sizes = [f.stat().st_size if f.exists() else 0 for f in files]
            if sizes != last_sizes:
                last_sizes, stable_since = sizes, time.monotonic()
            if time.monotonic() > deadline:
                raise RuntimeError("Back ends did not drain")
            time.sleep(0.5)
    finally:
        for proc in reversed(processes):
            stop_process(proc)
        monitor.destroy_node()
        rclpy.shutdown()
    for proc in nodes:
        if proc.returncode not in (0, -signal.SIGINT):
            raise RuntimeError(f"Node finalization failed with {proc.returncode}")


def score(args, meta, cfg):
    sys.path.insert(0, str(args.evaluator / "eval"))
    official = importlib.import_module("eval")
    truth = official.read_ground_truth(str(official.GT_DIR / f"{args.seq}.csv"))
    rows = [dict(point_id=p["id"], timestamp=p["timestamp"]) for p in truth]
    by_id = {p["id"]: p for p in truth}
    counts = {t["topic_metadata"]["name"]: t["message_count"] for t in meta["topics_with_message_count"]}
    lidar, _, gnss, _ = sensor_topics(cfg)
    fix_stamps = []
    for path in meta["relative_file_paths"]:
        with sqlite3.connect((args.bag / path).as_uri() + "?mode=ro", uri=True) as db:
            for (data,) in db.execute(
                "SELECT data FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name=?)", (gnss,)
            ):
                stamp = deserialize_message(data, NavSatFix).header.stamp
                fix_stamps.append(stamp.sec + stamp.nanosec * 1e-9)
    fix_stamps = np.sort(fix_stamps)
    end = (meta["starting_time"]["nanoseconds_since_epoch"] + meta["duration"]["nanoseconds"]) * 1e-9
    results = {}
    for method in args.methods:
        run = args.out / method
        origin = json.loads((run / "enu_origin.json").read_text())
        with (run / "rtk_decisions.csv").open() as f:
            decisions = list(csv.DictReader(f))
        if (len(decisions) != counts[gnss] or len(decisions) != len(fix_stamps) or
                not np.allclose(sorted(float(d["stamp"]) for d in decisions), fix_stamps,
                                rtol=0, atol=1e-6)):
            raise ValueError(f"{method}: decision timestamps differ from input GNSS messages")
        res = {"rtk_reasons": dict(Counter(d["reason"] for d in decisions))}
        for kind in ["online", "offline"]:
            traj = run / f"traj_{kind}.txt"
            ts = np.loadtxt(traj, usecols=0)
            if not np.all(np.diff(ts) > 0) or abs(ts[-1] - end) > 1:
                raise ValueError(f"{method}/{kind}: incomplete or nonmonotonic trajectory (end {ts[-1]}, bag {end})")
            if kind == "offline" and len(ts) < 0.99 * counts[lidar]:
                raise ValueError(f"{method}: only {len(ts)} outputs for {counts[lidar]} scans")
            assoc = official.evaluate_trajectory(traj, rows, by_id, origin)
            if not assoc:
                raise ValueError(f"{method}/{kind}: no matching checkpoints")
            res[kind] = {**official.absolute_errors(assoc), **(official.se3_errors(assoc) or {}),
                         "frames": len(ts), "matched": len(assoc), "total": len(truth),
                         "missing": sorted(set(by_id) - {a["gt_idx"] for a in assoc}),
                         "start": ts[0], "end": ts[-1], "sha256": sha256(traj)}
        results[method] = res
    for method in ["rtk", "fast_lio_sam"]:
        results[method] = {}
        for kind, metrics, err in official.run_one(method, args.seq):
            if err:
                raise ValueError(err)
            results[method][kind] = metrics
    return results


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--seq", required=True)
    p.add_argument("--bag", required=True, type=Path)
    p.add_argument("--out", required=True, type=Path)
    p.add_argument("--config", type=Path, default=ROOT / "configs/rtk_slam_dataset.yaml")
    p.add_argument("--evaluator", type=Path, default=ROOT / "data/rtk-slam-eval")
    p.add_argument("--rate", type=float, default=2.0)
    p.add_argument("--methods", nargs="+", choices=METHODS, default=list(METHODS))
    args = p.parse_args()
    args.out, args.bag = args.out.resolve(), args.bag.resolve()
    if args.rate <= 0 or len(set(args.methods)) != len(args.methods):
        p.error("rate must be positive and methods unique")
    args.out.mkdir(parents=True, exist_ok=False)
    os.environ.setdefault("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")
    # Keep ROS_LOCALHOST_ONLY unset/0: CycloneDDS over lo drops >208KB PointCloud2
    # fragments under default Linux rmem_max; isolate runs via ROS_DOMAIN_ID instead.
    meta = yaml.safe_load((args.bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    frontend = executable("fast_lio", "fastlio_mapping")
    backend = executable("rtk_slam_backend", "rtk_slam_backend_node")
    manifest = {"sequence": args.seq, "methods": args.methods, "rate": args.rate,
                "git_head": git(ROOT, "rev-parse", "HEAD").decode().strip(),
                "algorithm_diff_sha256": hashlib.sha256(git(
                    ROOT, "diff", "HEAD", "--", "ros2_ws/src/FAST_LIO_ROS2",
                    "ros2_ws/src/rtk_slam_backend")).hexdigest(),
                "evaluator_head": git(args.evaluator, "rev-parse", "HEAD").decode().strip(),
                "config_sha256": sha256(args.config), "runner_sha256": sha256(Path(__file__)),
                "binary_sha256": {f.name: sha256(f) for f in [frontend, backend]},
                "bag_sha256": {f: sha256(args.bag / f) for f in meta["relative_file_paths"]},
                "ros_domain": os.getenv("ROS_DOMAIN_ID", "0")}
    (args.out / "manifest.json").write_text(json.dumps(manifest, indent=2))
    cfg = yaml.safe_load(args.config.read_text())
    replay(args, cfg, frontend, backend, manifest)
    manifest["metrics"] = score(args, meta, cfg)
    (args.out / "manifest.json").write_text(json.dumps(manifest, indent=2))
    print(json.dumps(manifest["metrics"], indent=2))


if __name__ == "__main__":
    main()
