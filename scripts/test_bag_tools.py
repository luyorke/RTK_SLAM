import ctypes
import hashlib
import os
import sqlite3
import tempfile
import unittest
from contextlib import closing
from pathlib import Path
from unittest.mock import patch

import yaml

import download_parallel as download
import slim_and_inspect_bag as slim


class BagTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.base = Path(temp.name)
        self.src = self.base / "raw"
        self.dst = self.base / "slim"
        self.src.mkdir()
        for index in (1, 0):
            with closing(sqlite3.connect(self.src / f"part{index}.db3")) as db:
                db.executescript("""
                    CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT, type TEXT,
                                        serialization_format TEXT, offered_qos_profiles TEXT);
                    CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER,
                                          timestamp INTEGER, data BLOB);
                    INSERT INTO topics VALUES (4,'/keep','Msg','cdr',''), (6,'/drop','Img','cdr','');
                    INSERT INTO messages VALUES (1,6,1,x'ee');
                """)
                db.execute("INSERT INTO messages VALUES (2,4,?,?)", (100+index, bytes([index])))
                db.commit()
        self.meta = self.src / "metadata.yaml"
        self.meta.write_text(yaml.safe_dump({"rosbag2_bagfile_information": {
            "version": 5, "storage_identifier": "sqlite3",
            "relative_file_paths": ["part0.db3", "part1.db3"], "message_count": 4,
            "topics_with_message_count": [
                {"topic_metadata": {"name": name, "type": kind, "serialization_format": "cdr",
                                     "offered_qos_profiles": ""}, "message_count": 2}
                for name, kind in [("/keep", "Msg"), ("/drop", "Img")]
            ]}}))

    def test_split_bag_paths_counts_and_payload(self):
        slim.slim_sqlite_bag(self.src, self.dst, {"/keep"})
        info = yaml.safe_load((self.dst / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
        self.assertEqual(info["relative_file_paths"], ["part0.db3", "part1.db3"])
        self.assertEqual([f["message_count"] for f in info["files"]], [1, 1])
        self.assertEqual(info["message_count"], 2)
        self.assertEqual(info["duration"]["nanoseconds"], 1)
        for i in range(2):
            with closing(sqlite3.connect(self.dst / f"part{i}.db3")) as db:
                self.assertEqual(db.execute("SELECT data FROM messages").fetchall(), [(bytes([i]),)])

    def test_keeps_existing_output_and_rejects_overlap(self):
        self.dst.mkdir()
        marker = self.dst / "marker"
        marker.touch()
        with self.assertRaises(FileExistsError):
            slim.slim_sqlite_bag(self.src, self.dst, {"/keep"})
        self.assertTrue(marker.exists())
        with self.assertRaises(ValueError):
            slim.slim_sqlite_bag(self.src, self.src / "child", {"/keep"})

    def test_truncated_manifest_is_never_published(self):
        (self.src / "part1.db3").unlink()
        with self.assertRaises((FileNotFoundError, ValueError)):
            slim.slim_sqlite_bag(self.src, self.dst, {"/keep"})
        self.assertFalse(self.dst.exists())

    def test_preserves_source_on_missing_requested_topic_or_unknown_files(self):
        with self.assertRaises(ValueError):
            slim.slim_sqlite_bag(self.src, self.dst, {"/keep", "/absent"})
        (self.src / "notes").touch()
        with self.assertRaises(ValueError):
            slim.slim_sqlite_bag(self.src, self.dst, {"/keep"}, delete_input=True)
        self.assertEqual(len(list(self.src.iterdir())), 4)

    def test_zero_message_declared_topic(self):
        # Real-robot bags commonly declare a topic with 0 messages in metadata.yaml.
        meta = yaml.safe_load(self.meta.read_text())
        meta["rosbag2_bagfile_information"]["topics_with_message_count"].append({
            "topic_metadata": {"name": "/empty", "type": "Msg",
                               "serialization_format": "cdr", "offered_qos_profiles": ""},
            "message_count": 0,
        })
        self.meta.write_text(yaml.safe_dump(meta))
        slim.slim_sqlite_bag(self.src, self.dst, {"/keep"})
        self.assertTrue((self.dst / "metadata.yaml").exists())

    @unittest.skipUnless(os.getenv("WSL_DISTRO_NAME") and __file__.startswith("/mnt/"),
                         "requires WSL with the project on a Windows drive")
    def test_drvfs_publication_preserves_concurrently_created_destination(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parents[1]) as temp:
            stage = Path(temp) / "stage"
            target = Path(temp) / "录制 '’ output"
            stage.mkdir()
            payload = stage / "bag.db3"
            payload.touch()
            libc = ctypes.CDLL(None, use_errno=True)
            renameat2 = libc.renameat2

            def create_destination_after_renameat2(*args):
                result = renameat2(*args)
                error = ctypes.get_errno()
                target.mkdir()
                ctypes.set_errno(error)
                return result

            with patch.object(libc, "renameat2", side_effect=create_destination_after_renameat2), \
                 patch.object(slim.ctypes, "CDLL", return_value=libc), \
                 patch.object(slim.os.path, "lexists", return_value=False):
                with self.assertRaises(OSError):
                    slim._publish_directory(stage, target)
            self.assertEqual(list(target.iterdir()), [])
            self.assertTrue(payload.is_file())

            target.rmdir()
            slim._publish_directory(stage, target)
            self.assertTrue((target / payload.name).is_file())
            self.assertFalse(stage.exists())


class DownloadTests(unittest.TestCase):
    def test_mismatching_existing_output_is_preserved(self):
        with tempfile.TemporaryDirectory() as t:
            out = Path(t) / "bag"
            out.write_bytes(b"mine")
            with self.assertRaises(FileExistsError):
                download.download_parallel("https://example.invalid/bag", out, sha256="0"*64)
            self.assertEqual(out.read_bytes(), b"mine")


if __name__ == "__main__":
    unittest.main()
