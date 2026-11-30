#!/usr/bin/env python3
"""
Slim a ROS 2 SQLite (.db3) rosbag by removing unused camera topics and inspect
LiDAR PointCloud2 fields, IMU acceleration scale (g vs m/s^2), and NavSatFix
status/covariance distributions.

Usage:
  python3 scripts/slim_and_inspect_bag.py --input <raw_bag_dir> --output <slim_bag_dir> [--delete-input]
"""

import argparse
import os
import shutil
import sqlite3
import struct
from collections import Counter
from pathlib import Path
import yaml

import rclpy
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


KEEP_TOPICS_DEFAULT = {"/livox/points", "/livox/imu", "/gnss/fix"}


def slim_sqlite_bag(input_dir: Path, output_dir: Path, keep_topics: set[str]) -> Path:
    db_files = list(input_dir.glob("*.db3"))
    if not db_files:
        raise FileNotFoundError(f"No .db3 file found in {input_dir}")
    src_db = db_files[0]

    if output_dir.exists():
        shutil.rmtree(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    dst_db = output_dir / src_db.name

    src_conn = sqlite3.connect(str(src_db))
    dst_conn = sqlite3.connect(str(dst_db))
    src_cur = src_conn.cursor()
    dst_cur = dst_conn.cursor()

    # Copy exact schema from source rosbag2 sqlite3 database
    for (sql,) in src_cur.execute(
        "SELECT sql FROM sqlite_master WHERE sql IS NOT NULL AND type IN ('table', 'index')"
    ):
        dst_cur.execute(sql)

    # Copy metadata table if present
    tables = {
        r[0]
        for r in src_cur.execute("SELECT name FROM sqlite_master WHERE type='table'")
    }
    if "schema" in tables:
        rows = src_cur.execute("SELECT * FROM schema").fetchall()
        if rows:
            placeholders = ",".join("?" * len(rows[0]))
            dst_cur.executemany(f"INSERT INTO schema VALUES ({placeholders})", rows)

    topic_cols = [r[1] for r in src_cur.execute("PRAGMA table_info(topics)")]
    all_topics = src_cur.execute("SELECT * FROM topics").fetchall()
    id_idx = topic_cols.index("id")
    name_idx = topic_cols.index("name")

    kept_topic_rows = [r for r in all_topics if r[name_idx] in keep_topics]
    kept_ids = [r[id_idx] for r in kept_topic_rows]
    if not kept_ids:
        avail = [r[name_idx] for r in all_topics]
        raise RuntimeError(f"None of {keep_topics} found in bag! Available: {avail}")

    placeholders_t = ",".join("?" * len(topic_cols))
    dst_cur.executemany(f"INSERT INTO topics VALUES ({placeholders_t})", kept_topic_rows)

    # Stream kept messages in batches to avoid high RAM usage
    id_list_sql = ",".join(str(int(i)) for i in kept_ids)
    msg_cols = [r[1] for r in src_cur.execute("PRAGMA table_info(messages)")]
    placeholders_m = ",".join("?" * len(msg_cols))

    counts = Counter()
    min_ts, max_ts = None, None
    batch = []
    tid_idx = msg_cols.index("topic_id")
    ts_idx = msg_cols.index("timestamp")

    for row in src_cur.execute(
        f"SELECT * FROM messages WHERE topic_id IN ({id_list_sql}) ORDER BY timestamp ASC"
    ):
        counts[row[tid_idx]] += 1
        ts = row[ts_idx]
        if min_ts is None or ts < min_ts:
            min_ts = ts
        if max_ts is None or ts > max_ts:
            max_ts = ts
        batch.append(row)
        if len(batch) >= 5000:
            dst_cur.executemany(f"INSERT INTO messages VALUES ({placeholders_m})", batch)
            batch.clear()
    if batch:
        dst_cur.executemany(f"INSERT INTO messages VALUES ({placeholders_m})", batch)

    dst_conn.commit()
    src_conn.close()
    dst_conn.close()

    # Build clean ROS 2 Humble-compatible metadata.yaml matching kept topics
    meta_src = input_dir / "metadata.yaml"
    if meta_src.exists():
        meta = yaml.safe_load(meta_src.read_text(encoding="utf-8"))
        info = meta["rosbag2_bagfile_information"]
        id_to_name = {r[id_idx]: r[name_idx] for r in kept_topic_rows}
        name_to_count = {id_to_name[tid]: c for tid, c in counts.items()}
        kept_meta = []
        for t in info["topics_with_message_count"]:
            tname = t["topic_metadata"]["name"]
            if tname in keep_topics:
                tm = dict(t["topic_metadata"])
                tm.pop("type_description_hash", None)
                kept_meta.append({
                    "topic_metadata": tm,
                    "message_count": int(name_to_count.get(tname, 0)),
                })
        info["topics_with_message_count"] = kept_meta
        info["message_count"] = int(sum(counts.values()))
        info["relative_file_paths"] = [dst_db.name]
        info["version"] = 5
        info.pop("custom_data", None)
        info.pop("ros_distro", None)
        if min_ts is not None and max_ts is not None:
            info["starting_time"] = {"nanoseconds_since_epoch": int(min_ts)}
            info["duration"] = {"nanoseconds": int(max_ts - min_ts)}
            info["files"] = [{
                "path": dst_db.name,
                "starting_time": {"nanoseconds_since_epoch": int(min_ts)},
                "duration": {"nanoseconds": int(max_ts - min_ts)},
                "message_count": int(sum(counts.values())),
            }]
        (output_dir / "metadata.yaml").write_text(
            yaml.safe_dump(meta, sort_keys=False), encoding="utf-8"
        )

    src_gb = src_db.stat().st_size / 1e9
    dst_gb = dst_db.stat().st_size / 1e9
    print(f"[SLIM] {src_db.name}: {src_gb:.2f} GB -> {dst_gb:.2f} GB ({sum(counts.values())} msgs)")
    return dst_db


def inspect_bag(db_path: Path) -> None:
    conn = sqlite3.connect(str(db_path))
    cur = conn.cursor()
    topics = {r[0]: (r[1], r[2]) for r in cur.execute("SELECT id, name, type FROM topics")}
    print(f"\n=== Inspecting {db_path} ===")
    for tid, (name, ttype) in topics.items():
        cnt = cur.execute("SELECT COUNT(*) FROM messages WHERE topic_id=?", (tid,)).fetchone()[0]
        print(f"  Topic {name} ({ttype}): {cnt} msgs")

    # Inspect PointCloud2 fields & first few timestamps
    for tid, (name, ttype) in topics.items():
        if ttype == "sensor_msgs/msg/PointCloud2":
            cls = get_message(ttype)
            row = cur.execute(
                "SELECT timestamp, data FROM messages WHERE topic_id=? LIMIT 1", (tid,)
            ).fetchone()
            if row:
                msg = deserialize_message(row[1], cls)
                fields = [(f.name, f.datatype, f.offset) for f in msg.fields]
                print(
                    f"  [PointCloud2 {name}] width={msg.width} height={msg.height} "
                    f"point_step={msg.point_step} fields={fields}"
                )
                # Inspect timestamp field values if present
                for f in msg.fields:
                    if f.name in ("timestamp", "time", "t", "offset_time") and msg.width > 1:
                        fmt = {7: "<f", 8: "<d", 6: "<I"}[f.datatype]
                        v0 = struct.unpack_from(fmt, msg.data, f.offset)[0]
                        v1 = struct.unpack_from(
                            fmt, msg.data, (msg.width - 1) * msg.point_step + f.offset
                        )[0]
                        print(f"    field '{f.name}': first={v0} last={v1} diff={v1 - v0}")

        elif ttype == "sensor_msgs/msg/Imu":
            cls = get_message(ttype)
            norms = []
            for (data,) in cur.execute(
                "SELECT data FROM messages WHERE topic_id=? LIMIT 200", (tid,)
            ):
                msg = deserialize_message(data, cls)
                a = msg.linear_acceleration
                norms.append((a.x**2 + a.y**2 + a.z**2) ** 0.5)
            if norms:
                mean_norm = sum(norms) / len(norms)
                unit_hint = "g (set imu_acc_scale=9.80665 or auto)" if mean_norm < 3.0 else "m/s^2"
                print(f"  [Imu {name}] first-200 mean |acc| = {mean_norm:.4f} -> likely {unit_hint}")

        elif ttype == "sensor_msgs/msg/NavSatFix":
            cls = get_message(ttype)
            statuses = Counter()
            cov_xy_by_status = {}
            alts = []
            for (data,) in cur.execute(
                "SELECT data FROM messages WHERE topic_id=?", (tid,)
            ):
                msg = deserialize_message(data, cls)
                st = msg.status.status
                statuses[st] += 1
                cxx = msg.position_covariance[0]
                cov_xy_by_status.setdefault(st, []).append(cxx ** 0.5 if cxx >= 0 else -1.0)
                if len(alts) < 5:
                    alts.append(msg.altitude)
            print(f"  [NavSatFix {name}] status counts = {dict(statuses)}")
            for st, vals in sorted(cov_xy_by_status.items()):
                vals_s = sorted(vals)
                print(
                    f"    status={st}: n={len(vals)} std_x min={vals_s[0]:.4f} "
                    f"med={vals_s[len(vals_s)//2]:.4f} max={vals_s[-1]:.4f}"
                )
            print(f"    sample altitudes: {[round(a, 2) for a in alts]}")
    conn.close()


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--input", required=True, help="Raw ROS 2 bag directory")
    p.add_argument("--output", required=True, help="Output slim ROS 2 bag directory")
    p.add_argument("--delete-input", action="store_true", help="Delete input directory after slimming")
    args = p.parse_args()

    inp = Path(args.input)
    out = Path(args.output)
    dst_db = slim_sqlite_bag(inp, out, KEEP_TOPICS_DEFAULT)
    inspect_bag(dst_db)
    if args.delete_input:
        shutil.rmtree(inp)
        print(f"[CLEANUP] Deleted raw input directory: {inp}")


if __name__ == "__main__":
    main()
