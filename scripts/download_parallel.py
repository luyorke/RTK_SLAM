#!/usr/bin/env python3
"""Resume a range download and publish it only after verifying the official SHA-256."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path
import re
import time
import urllib.request


CHUNK_SIZE = 32 * 1024 * 1024


def _sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(4 * 1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _opener(proxy):
    if proxy:
        return urllib.request.build_opener(urllib.request.ProxyHandler({"http": proxy, "https": proxy}))
    return urllib.request.build_opener()


@contextmanager
def _exclusive_file(path):
    # The OS releases the lock even if the downloader is killed.
    with path.open("a+b") as f:
        if os.name == "nt":
            import msvcrt
            # Lock a byte beyond the data so worker handles may write the first range.
            f.seek(2 ** 62)
            msvcrt.locking(f.fileno(), msvcrt.LK_NBLCK, 1)
        else:
            import fcntl
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield f


def _fetch_range(opener, url, partial, start, stop, total):
    req = urllib.request.Request(url, headers={
        "Range": f"bytes={start}-{stop - 1}", "Accept-Encoding": "identity",
    })
    expected_range = f"bytes {start}-{stop - 1}/{total}"
    for attempt in range(4):
        try:
            with opener.open(req, timeout=60) as response:
                length = response.headers.get("Content-Length")
                if (response.status != 206 or response.headers.get("Content-Range") != expected_range
                        or response.headers.get("Content-Encoding", "identity") != "identity"
                        or (length is not None and int(length) != stop - start)):
                    raise ValueError(f"Invalid HTTP range response for {expected_range}")
                with partial.open("r+b") as part:
                    part.seek(start)
                    remaining = stop - start
                    while remaining:
                        block = response.read(min(1024 * 1024, remaining))
                        if not block:
                            raise EOFError(f"Truncated response for {expected_range}")
                        part.write(block)
                        remaining -= len(block)
                    if response.read(1):
                        raise ValueError(f"Oversized response for {expected_range}")
                    part.flush()
                    os.fsync(part.fileno())
            return start
        except (OSError, EOFError) as exc:
            if attempt == 3:
                raise
            print(f"[DL] retry {start}: {exc}", flush=True)
            time.sleep(2 ** attempt)


def download_parallel(url: str, out_path: Path, workers: int = 8, proxy: str = "", *, sha256: str):
    expected = sha256.lower()
    if not re.fullmatch(r"[0-9a-f]{64}", expected) or workers < 1:
        raise ValueError("An official 64-hex SHA-256 and a positive worker count are required")
    if out_path.exists():
        if out_path.is_file() and _sha256(out_path) == expected:
            return
        raise FileExistsError(f"Preserving existing output with different contents: {out_path}")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    partial = out_path.with_name(f".{out_path.name}.{expected}.part")
    checkpoint = partial.with_suffix(".ranges.json")
    opener = _opener(proxy)
    head = urllib.request.Request(url, method="HEAD", headers={"Accept-Encoding": "identity"})
    with opener.open(head, timeout=60) as response:
        total = int(response.headers["Content-Length"])
    if total < 0:
        raise ValueError("Invalid remote length")
    starts = set(range(0, total, CHUNK_SIZE))
    with _exclusive_file(partial) as lock:
        if out_path.exists():
            raise FileExistsError(out_path)
        if lock.seek(0, os.SEEK_END) == total and checkpoint.exists():
            state = json.loads(checkpoint.read_text())
            done = set(state["starts"]) if (state["total"], state["chunk_size"]) == (total, CHUNK_SIZE) else set()
        else:
            done = set()
        done &= starts
        # Before resizing a partial file, invalidate any checkpoints recorded for its old contents.
        if not done:
            checkpoint.unlink(missing_ok=True)
        lock.truncate(total)
        with ThreadPoolExecutor(max_workers=workers) as pool:
            futures = [pool.submit(_fetch_range, opener, url, partial, a, min(total, a + CHUNK_SIZE), total)
                       for a in sorted(starts - done)]
            for future in as_completed(futures):
                done.add(future.result())
                tmp = checkpoint.with_suffix(".tmp")
                tmp.write_text(json.dumps({"total": total, "chunk_size": CHUNK_SIZE, "starts": sorted(done)}))
                os.replace(tmp, checkpoint)
                print(f"[DL] {len(done)}/{len(starts)} ranges complete", flush=True)
        if _sha256(partial) != expected:
            checkpoint.unlink(missing_ok=True)
            raise ValueError(f"SHA-256 mismatch for {out_path.name}; retry will refetch every range")
        # A hard link publishes the verified bytes atomically and fails if the name is taken.
        os.link(partial, out_path)
        checkpoint.unlink(missing_ok=True)
    partial.unlink()
    print(f"[DL] SHA-256 {expected}  {out_path}", flush=True)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--url", required=True)
    p.add_argument("--output", required=True, type=Path)
    p.add_argument("--sha256", required=True, help="Official SHA-256 (Hugging Face LFS oid)")
    p.add_argument("--workers", type=int, default=8)
    p.add_argument("--proxy", default=os.environ.get("https_proxy", ""))
    args = p.parse_args()
    download_parallel(args.url, args.output, args.workers, args.proxy, sha256=args.sha256)


if __name__ == "__main__":
    main()
