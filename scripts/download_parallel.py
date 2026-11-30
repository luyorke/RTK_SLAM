#!/usr/bin/env python3
"""Multi-connection resumable HTTP Range downloader for large Hugging Face .db3 bags."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import os
from pathlib import Path
import time
import urllib.request


def _build_opener(proxy: str):
    handlers = []
    if proxy:
        handlers.append(urllib.request.ProxyHandler({"http": proxy, "https": proxy}))
    return urllib.request.build_opener(*handlers)


def _get_size(opener, url: str) -> int:
    req = urllib.request.Request(url, method="HEAD")
    with opener.open(req, timeout=30) as resp:
        return int(resp.headers["Content-Length"])


def _download_chunk(proxy: str, url: str, out_path: Path, start: int, end: int, idx: int) -> int:
    opener = _build_opener(proxy)
    chunk_len = end - start + 1
    written = 0
    for attempt in range(8):
        try:
            cur_start = start + written
            if cur_start > end:
                return written
            req = urllib.request.Request(url, headers={"Range": f"bytes={cur_start}-{end}"})
            with opener.open(req, timeout=60) as resp:
                with open(out_path, "r+b") as f:
                    f.seek(cur_start)
                    while True:
                        buf = resp.read(1024 * 512)
                        if not buf:
                            break
                        f.write(buf)
                        written += len(buf)
            if written >= chunk_len:
                return written
        except Exception as exc:
            print(f"[chunk {idx}] retry {attempt + 1} at offset {written}/{chunk_len}: {exc}", flush=True)
            time.sleep(2.0 * (attempt + 1))
    raise RuntimeError(f"Chunk {idx} failed after retries ({written}/{chunk_len})")


def download_parallel(url: str, out_path: Path, workers: int = 8, proxy: str = "") -> None:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    opener = _build_opener(proxy)
    total = _get_size(opener, url)
    print(f"[DL] {out_path.name}: {total / 1e9:.2f} GB using {workers} streams", flush=True)

    # Pre-create sparse file of exact target size
    with open(out_path, "wb") as f:
        f.truncate(total)

    chunk_size = (total + workers - 1) // workers
    ranges = []
    for i in range(workers):
        s = i * chunk_size
        e = min(total - 1, (i + 1) * chunk_size - 1)
        if s <= e:
            ranges.append((i, s, e))

    t0 = time.time()
    done_bytes = 0
    with ThreadPoolExecutor(max_workers=workers) as ex:
        futs = {
            ex.submit(_download_chunk, proxy, url, out_path, s, e, i): (i, e - s + 1)
            for i, s, e in ranges
        }
        for fut in as_completed(futs):
            idx, clen = futs[fut]
            got = fut.result()
            done_bytes += got
            dt = max(0.1, time.time() - t0)
            print(
                f"[DL] chunk {idx} done ({got/1e6:.1f} MB) | "
                f"total {done_bytes/1e9:.2f}/{total/1e9:.2f} GB ({done_bytes/dt/1e6:.2f} MB/s)",
                flush=True,
            )

    actual = out_path.stat().st_size
    if actual != total:
        raise RuntimeError(f"Size mismatch: expected {total}, got {actual}")
    print(f"[DL] Completed {out_path} in {time.time() - t0:.1f}s", flush=True)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--url", required=True)
    p.add_argument("--output", required=True)
    p.add_argument("--workers", type=int, default=8)
    p.add_argument("--proxy", default=os.environ.get("https_proxy", ""))
    args = p.parse_args()
    download_parallel(args.url, Path(args.output), workers=args.workers, proxy=args.proxy)


if __name__ == "__main__":
    main()
