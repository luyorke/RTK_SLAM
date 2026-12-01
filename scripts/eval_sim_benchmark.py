#!/usr/bin/env python3
"""
Evaluate Phase 3 Gazebo quadruped RTK-SLAM trajectories against exact simulation ground truth
WITHOUT SE(3) alignment (global absolute accuracy) across Zones A, B, C, D,
with optional bag-level RTK quality, gate decisions and joint motion.
"""

import argparse
from contextlib import closing
import json
import csv
import sqlite3
from collections import Counter, defaultdict
from pathlib import Path
import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from rtk_sim_degrader.degrader_core import lla_to_enu


def load_tum(path: Path):
    data = np.loadtxt(path)
    if data.ndim == 1:
        data = data[np.newaxis, :]
    return data[:, 0], data[:, 1:4], data[:, 4:8]


def _in_bounds(p, bounds):
    bx, by, bz = bounds["x"], bounds["y"], bounds["z"]
    return bx[0] <= p[0] <= bx[1] and by[0] <= p[1] <= by[1] and bz[0] <= p[2] <= bz[1]


def classify_zone(pos, degrader_cfg):
    for z in degrader_cfg.get("zones", []):
        if _in_bounds(pos, z["bounds"]):
            return z["name"]
    return degrader_cfg["default_open_sky"]["name"]


def bag_observations(db3, gt_path, cfg, decision_path):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import JointState, NavSatFix

    gt_ts, gt_pos, gt_quat = load_tum(gt_path)
    decisions = {}
    if decision_path:
        with decision_path.open() as stream:
            for row in csv.DictReader(stream):
                stamp = round(float(row["stamp"]), 9)
                if stamp in decisions:
                    raise ValueError(f"Duplicate backend decision at {stamp}")
                decisions[stamp] = row["decision"]

    by_zone = defaultdict(lambda: {"status_counts": Counter(), "decisions": Counter(), "errors": []})
    joints = {}
    db_files = sorted(db3.glob("*.db3")) if db3.is_dir() else [db3]
    if not db_files:
        raise FileNotFoundError(f"No .db3 files found in {db3}")
    for db_file in db_files:
        with closing(sqlite3.connect(f"{db_file.resolve().as_uri()}?mode=ro&immutable=1", uri=True)) as conn:
            def samples(topic):
                return conn.execute("SELECT data FROM messages JOIN topics ON topics.id=messages.topic_id "
                                    "WHERE topics.name=? ORDER BY messages.timestamp", (topic,))

            for (blob,) in samples("/gnss/fix"):
                fix = deserialize_message(blob, NavSatFix)
                stamp = round(fix.header.stamp.sec + fix.header.stamp.nanosec * 1e-9, 9)
                idx = int(np.argmin(np.abs(gt_ts - stamp)))
                if abs(gt_ts[idx] - stamp) > 0.12:
                    raise ValueError(f"No independent ground truth at RTK stamp {stamp}")
                zone = by_zone[classify_zone(gt_pos[idx], cfg)]
                status = fix.status.status
                zone["status_counts"][status] += 1
                if decision_path:
                    zone["decisions"][decisions.pop(stamp, "missing")] += 1
                if status >= 0:
                    truth = gt_pos[idx] + Rotation.from_quat(gt_quat[idx]).apply(cfg["lever_arm_base"])
                    measured = lla_to_enu((fix.latitude, fix.longitude, fix.altitude), cfg["origin_lla"])
                    zone["errors"].append(measured - truth)
            for (blob,) in samples("/joint_states"):
                msg = deserialize_message(blob, JointState)
                for name, pos in zip(msg.name, msg.position):
                    lo, hi = joints.get(name, (pos, pos))
                    joints[name] = min(lo, pos), max(hi, pos)
    if decisions:
        raise ValueError(f"{len(decisions)} backend decisions do not match bag timestamps")

    all_errors = [err for stats in by_zone.values() for err in stats["errors"]]
    for stats in by_zone.values():
        errors = stats.pop("errors")
        if errors:
            stats["antenna_rmse_3d_m"] = float(np.sqrt(np.mean(np.sum(np.square(errors), axis=1))))
            stats["antenna_mean_error_enu_m"] = np.mean(errors, axis=0).tolist()
    return {"zones": dict(by_zone), "standalone_available": len(all_errors),
            "standalone_antenna_rmse_3d_m": float(np.sqrt(np.mean(np.sum(np.square(all_errors), axis=1)))),
            "joint_excursion_rad": {k: hi - lo for k, (lo, hi) in joints.items()}}


def evaluate_run(run_dir: Path, gt_path: Path, degrader_cfg: dict) -> dict:
    gt_ts, gt_pos, gt_q = load_tum(gt_path)
    origin_world_lla = tuple(degrader_cfg["origin_lla"])

    origin_run_lla = tuple(json.loads((run_dir / "enu_origin.json").read_text(encoding="utf-8")))
    run_origin_in_world = lla_to_enu(origin_run_lla, origin_world_lla)

    res = {}
    for label, fname in [("online", "traj_online.txt"), ("offline", "traj_offline.txt")]:
        p = run_dir / fname
        if not p.exists() or p.stat().st_size == 0:
            continue
        ts, pos_local, est_q = load_tum(p)
        pos_world = pos_local + run_origin_in_world

        gt_indices = []
        matched = []
        errs_all = []
        errs_by_zone = {}
        for sample, (t_i, p_i) in enumerate(zip(ts, pos_world)):
            idx = int(np.argmin(np.abs(gt_ts - t_i)))
            if abs(gt_ts[idx] - t_i) > 0.12:
                continue
            matched.append(sample)
            gt_indices.append(idx)
            gt_p = gt_pos[idx]
            e = float(np.linalg.norm(p_i - gt_p))
            errs_all.append(e)
            zname = classify_zone(gt_p, degrader_cfg)
            errs_by_zone.setdefault(zname, []).append(e)

        if not matched:
            raise ValueError(f"No trajectory timestamps match ground truth in {p}")
        matched = np.asarray(matched)
        gt_indices = np.asarray(gt_indices)
        matched_times = ts[matched]
        # Pairs nearest one second, tolerance half a nominal 10 Hz scan.
        rpe = []
        for i, start in enumerate(matched_times):
            j = np.argmin(np.abs(matched_times - start - 1.0))
            if abs(matched_times[j] - start - 1.0) > 0.051:
                continue
            a, b = matched[i], matched[j]
            u, v = gt_indices[i], gt_indices[j]
            est_delta = Rotation.from_quat(est_q[a]).inv().apply(pos_world[b] - pos_world[a])
            gt_delta = Rotation.from_quat(gt_q[u]).inv().apply(gt_pos[v] - gt_pos[u])
            rpe.append(np.linalg.norm(est_delta - gt_delta))
        arr = np.array(errs_all, dtype=float)
        zone_stats = {}
        for zn, vals in errs_by_zone.items():
            za = np.array(vals, dtype=float)
            zone_stats[zn] = {
                "n": int(len(za)),
                "rmse": float(np.sqrt(np.mean(za ** 2))),
                "max": float(np.max(za)),
            }

        # Frame-to-frame jump checks:
        # 1) max_gt_rel_jump_m: true non-physical jump relative to matched GT displacement
        # 2) max_excess_step: legacy bound above 2.5 m/s * dt
        max_gt_rel_jump_m = 0.0
        for k in range(1, len(matched)):
            a_prev, a_cur = matched[k - 1], matched[k]
            dt = ts[a_cur] - ts[a_prev]
            if dt <= 1e-6 or dt > 0.5:
                continue
            u_prev, u_cur = gt_indices[k - 1], gt_indices[k]
            d_est = pos_world[a_cur] - pos_world[a_prev]
            d_gt = gt_pos[u_cur] - gt_pos[u_prev]
            rel_jump = float(np.linalg.norm(d_est - d_gt))
            if rel_jump > max_gt_rel_jump_m:
                max_gt_rel_jump_m = rel_jump

        max_excess_step = 0.0
        for i in range(1, len(ts)):
            dt = ts[i] - ts[i - 1]
            if dt <= 1e-6 or dt > 0.5:
                continue
            step = float(np.linalg.norm(pos_world[i] - pos_world[i - 1]))
            excess = max(0.0, step - 2.5 * dt)
            if excess > max_excess_step:
                max_excess_step = excess

        res[label] = {
            "n": int(len(arr)),
            "rmse_3d": float(np.sqrt(np.mean(arr ** 2))),
            "mean_3d": float(np.mean(arr)),
            "rpe_translation_1s_rmse_m": float(np.sqrt(np.mean(np.square(rpe)))) if rpe else None,
            "rpe_pairs_1s": len(rpe),
            "max_3d": float(np.max(arr)),
            "max_gt_rel_jump_m": max_gt_rel_jump_m,
            "max_excess_step": max_excess_step,
            "zones": zone_stats,
        }
    return res


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--gt", required=True, help="Ground truth TUM file (sim_4zone_gt.txt)")
    p.add_argument("--degrader-config", required=True)
    p.add_argument("--runs", nargs="+", required=True, help="Pairs of name=dir")
    p.add_argument("--json-out", default="")
    p.add_argument("--bag", type=Path, help="SQLite3 bag to evaluate standalone RTK and joint motion")
    p.add_argument("--decisions", type=Path, help="Optional backend decision CSV for this bag")
    p.add_argument("--quality-transitions", action="store_true")
    args = p.parse_args()

    degrader_cfg = yaml.safe_load(Path(args.degrader_config).read_text(encoding="utf-8"))
    if args.quality_transitions:
        degrader_cfg["zones"] = degrader_cfg["quality_transition_zones"] + degrader_cfg["zones"]
    if args.decisions and not args.bag:
        p.error("--decisions requires --bag")
    summary = {}
    for item in args.runs:
        name, d = item.split("=", 1)
        summary[name] = evaluate_run(Path(d), Path(args.gt), degrader_cfg)

    print("\n=== Phase 3 Gazebo Quadruped Benchmark (No-SE3-Alignment Global RMSE [m]) ===")
    for name, metrics in summary.items():
        print(f"\n[{name}]")
        for kind in ("online", "offline"):
            if kind not in metrics:
                continue
            m = metrics[kind]
            print(
                f"  {kind:7s}: overall RMSE={m['rmse_3d']:.4f} m "
                f"(max={m['max_3d']:.4f} m, max_gt_rel_jump={m['max_gt_rel_jump_m']:.4f} m, "
                f"max_excess_step={m['max_excess_step']:.4f} m, n={m['n']})"
            )
            for zn, zm in sorted(m["zones"].items()):
                print(f"    - {zn:28s}: RMSE={zm['rmse']:.4f} m, max={zm['max']:.4f} m (n={zm['n']})")

    if args.bag:
        summary["bag_observations"] = bag_observations(args.bag, Path(args.gt), degrader_cfg, args.decisions)

    if args.json_out:
        Path(args.json_out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.json_out).write_text(json.dumps(summary, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
