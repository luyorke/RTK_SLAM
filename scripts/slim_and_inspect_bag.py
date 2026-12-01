#!/usr/bin/env python3
"""Filter all SQLite files in a closed ROS 2 bag and atomically publish a Humble bag."""

import argparse
import base64
from collections import Counter
from contextlib import closing
import ctypes
import errno
import os
from pathlib import Path, PureWindowsPath
import shutil
import sqlite3
import struct
import subprocess
import sys
import tempfile

import yaml


KEEP_TOPICS_DEFAULT = {"/livox/points", "/livox/imu", "/gnss/fix"}


def _publish_drvfs_directory(stage, output):
    paths = [subprocess.check_output(["wslpath", "-w", str(path)], text=True).rstrip("\r\n")
             for path in (stage, output)]
    for path in map(PureWindowsPath, paths):
        if len(path.drive) != 2 or any(part.endswith((" ", ".")) for part in path.parts[1:]):
            raise OSError(errno.EINVAL, "Expected a Windows drive path for atomic publication", str(output))

    # Windows Directory.Move rejects an existing destination, including an empty directory.
    source, target = (base64.b64encode(path.encode("utf-8")).decode("ascii") for path in paths)
    command = ("[Console]::OutputEncoding = [Text.Encoding]::UTF8; "
               f"$source = [Text.Encoding]::UTF8.GetString([Convert]::FromBase64String('{source}')); "
               f"$target = [Text.Encoding]::UTF8.GetString([Convert]::FromBase64String('{target}')); "
               "try { [System.IO.Directory]::Move($source, $target) } "
               "catch { [Console]::Error.WriteLine($_.Exception.Message); exit 1 }")
    encoded = base64.b64encode(command.encode("utf-16-le")).decode("ascii")
    result = subprocess.run(["powershell.exe", "-NoProfile", "-NonInteractive", "-EncodedCommand", encoded],
                            capture_output=True, text=True, errors="replace")
    if result.returncode:
        if os.path.lexists(output):
            raise FileExistsError(errno.EEXIST, os.strerror(errno.EEXIST), str(output))
        raise OSError(errno.EIO, result.stderr.strip() or "Windows directory move failed", str(output))


def _publish_directory(stage, output):
    if os.name == "nt":
        os.rename(stage, output)  # Windows refuses even an existing empty directory.
    elif sys.platform.startswith("linux"):
        libc = ctypes.CDLL(None, use_errno=True)
        libc.renameat2.argtypes = [
            ctypes.c_int, ctypes.c_char_p, ctypes.c_int, ctypes.c_char_p, ctypes.c_uint
        ]
        libc.renameat2.restype = ctypes.c_int
        if libc.renameat2(-100, os.fsencode(stage), -100, os.fsencode(output), 1) != 0:
            error = ctypes.get_errno()
            if error in (errno.EINVAL, errno.ENOSYS, errno.EOPNOTSUPP) and os.getenv("WSL_DISTRO_NAME"):
                _publish_drvfs_directory(stage, output)
                return
            raise OSError(error, os.strerror(error), str(output))
    else:
        raise OSError("Atomic no-replace directory publication requires Linux or Windows")


def _snapshot(folder, names, deleting):
    entries = {p.name: p for p in folder.iterdir()}
    databases = {name for name in entries if name.endswith(".db3")}
    if databases != set(names):
        raise ValueError("Database files differ from metadata.yaml relative_file_paths")
    if any(name.endswith(("-wal", "-shm", "-journal")) for name in entries):
        raise ValueError("Close and checkpoint the source bag before filtering")
    expected = set(names) | {"metadata.yaml"}
    if deleting and set(entries) != expected:
        raise ValueError("--delete-input requires a directory containing only the listed bag files")
    snapshot = {}
    for name in expected:
        path = entries[name]
        if path.is_symlink() or not path.is_file():
            raise ValueError(f"Expected a regular bag file: {path}")
        stat = path.stat()
        snapshot[name] = (stat.st_dev, stat.st_ino, stat.st_size, stat.st_mtime_ns)
    return snapshot


def _copy_db(src, dst, keep, verify_payloads):
    with closing(sqlite3.connect(dst.as_uri(), uri=True)) as db:
        db.execute("ATTACH DATABASE ? AS raw", (src.as_uri() + "?mode=ro",))
        db.execute("BEGIN")
        objects = db.execute("""
            SELECT type,name,sql FROM raw.sqlite_master
            WHERE sql IS NOT NULL AND name NOT LIKE 'sqlite_%'
            ORDER BY type DESC
        """).fetchall()
        tables = {name for kind, name, _ in objects if kind == "table"}
        supported = {"topics", "messages", "schema", "metadata", "message_definitions"}
        if not {"topics", "messages"} <= tables or tables - supported:
            raise ValueError(f"Unsupported ROS bag schema in {src}: {tables}")
        for kind, _, sql in objects:
            if kind == "table":
                db.execute(sql)
        marks = ",".join("?" for _ in keep)
        db.execute(f"INSERT INTO topics SELECT * FROM raw.topics WHERE name IN ({marks})", sorted(keep))
        if "schema" in tables:
            db.execute("INSERT INTO schema SELECT * FROM raw.schema")
        if "message_definitions" in tables:
            db.execute("""INSERT INTO message_definitions SELECT * FROM raw.message_definitions
                          WHERE topic_type IN (SELECT type FROM topics)""")
        db.execute("""INSERT INTO messages SELECT * FROM raw.messages
                      WHERE topic_id IN (SELECT id FROM topics)""")
        for kind, _, sql in objects:
            if kind == "index":
                db.execute(sql)
        raw_counts = Counter()
        for name, count in db.execute("""
            SELECT t.name, COUNT(*) FROM raw.messages m
            LEFT JOIN raw.topics t ON t.id=m.topic_id GROUP BY t.name
        """):
            if name is None:
                raise ValueError(f"Unknown topic ID in {src}")
            raw_counts[name] = count
        counts = Counter(dict(db.execute("""
            SELECT t.name, COUNT(m.id) FROM topics t LEFT JOIN messages m ON m.topic_id=t.id
            GROUP BY t.name
        """)))
        if any(n != raw_counts[name] for name, n in counts.items()):
            raise ValueError(f"Retained topic count mismatch in {src}")
        if verify_payloads:
            if db.execute("PRAGMA raw.integrity_check").fetchall() != [("ok",)]:
                raise ValueError(f"Source SQLite integrity check failed: {src}")
            mismatch = db.execute("""
                SELECT 1 FROM messages d LEFT JOIN raw.messages s ON d.id=s.id
                WHERE s.id IS NULL OR d.timestamp IS NOT s.timestamp
                OR d.topic_id IS NOT s.topic_id OR d.data IS NOT s.data LIMIT 1
            """).fetchone()
            if mismatch:
                raise ValueError(f"Retained payload mismatch in {src}")
        if db.execute("PRAGMA main.integrity_check").fetchall() != [("ok",)]:
            raise ValueError(f"Output SQLite integrity check failed: {dst}")
        ends = db.execute("SELECT MIN(timestamp),MAX(timestamp) FROM messages").fetchone()
        db.commit()
        return raw_counts, counts, ends


def _period(start, end):
    return {"starting_time": {"nanoseconds_since_epoch": start or 0},
            "duration": {"nanoseconds": end - start if start is not None else 0}}


def slim_sqlite_bag(input_dir: Path, output_dir: Path, keep_topics: set[str], *,
                    delete_input=False, inspector=None) -> Path:
    if delete_input and input_dir.is_symlink():
        raise ValueError("Cannot delete a symlinked bag directory")
    inp, out = input_dir.resolve(), output_dir.resolve()
    if inp == out or inp in out.parents or out in inp.parents:
        raise ValueError("Input and output directories overlap")
    if os.path.lexists(output_dir) or out.exists():
        raise FileExistsError(out)
    if not keep_topics:
        raise ValueError("Specify at least one topic")
    meta_path = inp / "metadata.yaml"
    with meta_path.open(encoding="utf-8") as f:
        meta_text = f.read()
    meta = yaml.safe_load(meta_text)
    info = meta["rosbag2_bagfile_information"]
    names = info["relative_file_paths"]
    if (info["storage_identifier"] != "sqlite3" or not names or len(names) != len(set(names))
            or any(Path(n).name != n or not n.endswith(".db3") for n in names)):
        raise ValueError("Expected distinct SQLite filenames in metadata.yaml")
    snapshot = _snapshot(inp, names, delete_input)
    topic_meta = info["topics_with_message_count"]
    declared = {t["topic_metadata"]["name"]: t["message_count"] for t in topic_meta}
    if not keep_topics <= set(declared):
        raise ValueError(f"Requested topics missing from manifest: {keep_topics - set(declared)}")

    all_counts, retained = Counter(), Counter()
    starts, ends, files = [], [], []
    out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=f".{out.name}-", dir=out.parent) as temporary:
        stage = Path(temporary) / "bag"
        stage.mkdir()
        for name in names:
            raw, counts, (start, end) = _copy_db(inp / name, stage / name, keep_topics, delete_input)
            all_counts.update(raw)
            retained.update(counts)
            if start is not None:
                starts.append(start)
                ends.append(end)
            files.append({"path": name, "message_count": sum(counts.values()), **_period(start, end)})
            print(f"[SLIM] {name}: kept {sum(counts.values())} messages", flush=True)
        expected_positive = Counter({k: v for k, v in declared.items() if v > 0})
        if (all_counts != expected_positive or sum(all_counts.values()) != info["message_count"]
                or set(retained) != keep_topics):
            raise ValueError("Source counts or topic declarations differ from manifest")
        info["topics_with_message_count"] = []
        for entry in topic_meta:
            tm = entry["topic_metadata"]
            if tm["name"] in keep_topics:
                tm.pop("type_description_hash", None)
                if isinstance(tm.get("offered_qos_profiles"), list):
                    tm["offered_qos_profiles"] = yaml.safe_dump(tm["offered_qos_profiles"])
                info["topics_with_message_count"].append({"topic_metadata": tm,
                                                         "message_count": retained[tm["name"]]})
        info.update(version=5, message_count=sum(retained.values()), files=files,
                    **_period(min(starts, default=None), max(ends, default=None)))
        info.pop("custom_data", None)
        info.pop("ros_distro", None)
        (stage / "metadata.yaml").write_text(yaml.safe_dump(meta, sort_keys=False), encoding="utf-8")
        if inspector:
            for name in names:
                inspector(stage / name)
        if snapshot != _snapshot(inp, names, delete_input) or meta_text != meta_path.read_text(encoding="utf-8"):
            raise ValueError("Source bag changed during conversion")
        _publish_directory(stage, out)
    if delete_input:
        if snapshot != _snapshot(inp, names, True):
            raise ValueError("Preserving source because it changed after publication")
        # Unlink only inventoried source files. Never recursively delete a directory.
        for name in [*names, "metadata.yaml"]:
            (inp / name).unlink()
        inp.rmdir()
    return out / names[0]


def inspect_bag(db_path: Path) -> None:
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    conn = sqlite3.connect(db_path.resolve().as_uri() + '?mode=ro', uri=True)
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
    p.add_argument("--input", required=True, type=Path, help="Closed raw ROS 2 bag directory")
    p.add_argument("--output", required=True, type=Path, help="New slim ROS 2 bag directory")
    p.add_argument("--delete-input", action="store_true", help="Delete verified raw files after publication")
    args = p.parse_args()
    slim_sqlite_bag(args.input, args.output, KEEP_TOPICS_DEFAULT,
                    delete_input=args.delete_input, inspector=inspect_bag)


if __name__ == "__main__":
    main()
