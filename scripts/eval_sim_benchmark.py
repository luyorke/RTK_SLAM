#!/usr/bin/env python3
"""
Evaluate Phase 3 Gazebo quadruped RTK-SLAM trajectories against exact simulation ground truth
WITHOUT SE(3) alignment (global absolute accuracy) across Zones A, B, C, D,
plus local odom frame-to-frame discontinuity check.
"""

import argparse
import json
import math
from pathlib import Path
import numpy as np
import yaml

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


def evaluate_run(run_dir: Path, gt_path: Path, degrader_cfg: dict) -> dict:
    gt_ts, gt_pos, _ = load_tum(gt_path)
    origin_world_lla = tuple(degrader_cfg["origin_lla"])

    origin_run_lla = tuple(json.loads((run_dir / "enu_origin.json").read_text(encoding="utf-8")))
    run_origin_in_world = lla_to_enu(origin_run_lla, origin_world_lla)

    res = {}
    for label, fname in [("online", "traj_online.txt"), ("offline", "traj_offline.txt")]:
        p = run_dir / fname
        if not p.exists() or p.stat().st_size == 0:
            continue
        ts, pos_local, _ = load_tum(p)
        pos_world = pos_local + run_origin_in_world

        errs_all = []
        errs_by_zone = {}
        for t_i, p_i in zip(ts, pos_world):
            idx = int(np.argmin(np.abs(gt_ts - t_i)))
            if abs(gt_ts[idx] - t_i) > 0.12:
                continue
            gt_p = gt_pos[idx]
            e = float(np.linalg.norm(p_i - gt_p))
            errs_all.append(e)
            zname = classify_zone(gt_p, degrader_cfg)
            errs_by_zone.setdefault(zname, []).append(e)

        arr = np.array(errs_all, dtype=float)
        zone_stats = {}
        for zn, vals in errs_by_zone.items():
            za = np.array(vals, dtype=float)
            zone_stats[zn] = {
                "n": int(len(za)),
                "rmse": float(np.sqrt(np.mean(za ** 2))),
                "max": float(np.max(za)),
            }

        # Frame-to-frame jump check (excess step over 2.5 m/s * dt)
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
            "max_3d": float(np.max(arr)),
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
    args = p.parse_args()

    degrader_cfg = yaml.safe_load(Path(args.degrader_config).read_text(encoding="utf-8"))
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
                f"(max={m['max_3d']:.4f} m, max_excess_step={m['max_excess_step']:.4f} m, n={m['n']})"
            )
            for zn, zm in sorted(m["zones"].items()):
                print(f"    - {zn:28s}: RMSE={zm['rmse']:.4f} m, max={zm['max']:.4f} m (n={zm['n']})")

    if args.json_out:
        Path(args.json_out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.json_out).write_text(json.dumps(summary, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
