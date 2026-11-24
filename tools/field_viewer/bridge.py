"""Serve the field viewer on this computer. Relay board telemetry via SSH or JSONL on stdin."""

import argparse
import json
import math
import re
import shlex
import subprocess
import sys
import threading
import time
import uuid
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

ROOT = Path(__file__).resolve().parent
ASSETS = {
    "index.html": "text/html",
    "view.css": "text/css",
    "odometry.js": "text/javascript",
    "viewer.js": "text/javascript",
    "map.js": "text/javascript",
}


def valid_int(value, low, high):
    return type(value) is int and low <= value <= high


def validate(row):
    if not valid_int(row["session"], 1, 0xFFFFFFFF):
        raise ValueError("invalid board session")
    if row["event"] == "encoder" and any(
        row[k] is None for k in ("encoder_ms", "left_counts", "right_counts")
    ):
        return
    if not valid_int(row["encoder_ms"], 0, 0xFFFFFFFF):
        raise ValueError("invalid acquisition time")
    if row["event"] == "encoder":
        if not all(
            valid_int(row[k], -0x80000000, 0x7FFFFFFF)
            for k in ("left_counts", "right_counts")
        ):
            raise ValueError("invalid wheel counts")
    elif not all(
        type(row[k]) in (float, int) and math.isfinite(row[k])
        for k in ("x", "y", "yaw")
    ):
        raise ValueError("invalid absolute pose")


class Feed:
    def __init__(self, capacity=4800):
        self.rows = deque(maxlen=capacity)
        self.lock = threading.Lock()
        self.sequence = 0
        self.generation = uuid.uuid4().hex
        self.status = "waiting"
        self.bad_lines = 0
        self.last = None
        self.last_sample = None

    def _append(self, row):
        # Called while holding self.lock. Discontinuities keep their place in the stream.
        self.sequence += 1
        self.rows.append((self.sequence, row))

    def _update_age(self, row):
        stamp = row["encoder_ms"]
        if stamp is None or row["left_counts"] is None or row["right_counts"] is None:
            self.last_sample = self.last = None
            return
        key = (row["session"], stamp)
        previous = self.last_sample
        if (
            previous is None
            or key[0] != previous[0]
            or 0 < (stamp - previous[1]) % 2**32 < 2**31
        ):
            self.last_sample = key
            self.last = time.monotonic()

    def read(self, stream):
        for line in stream:
            try:
                row = json.loads(line)
                if not isinstance(row, dict):
                    continue
                kind = row.get("event")
                if kind in ("encoder", "feedback"):
                    if "left_counts" not in row or "right_counts" not in row:
                        if kind == "feedback":
                            with self.lock:
                                self.status = "missing_counts"
                        continue
                    fields = ("session", "encoder_ms", "left_counts", "right_counts")
                    kind = "encoder"
                elif kind == "stream_break":
                    with self.lock:
                        self._append({"event": kind})
                        self.last_sample = self.last = None
                    continue
                elif kind == "pose_fix":
                    fields = ("session", "encoder_ms", "x", "y", "yaw")
                else:
                    continue
                clean = {"event": kind, **{k: row[k] for k in fields}}
                validate(clean)
            except (ValueError, KeyError, TypeError):
                with self.lock:
                    self.bad_lines += 1
                    self._append({"event": "stream_break"})
                    self.last_sample = self.last = None
                continue
            with self.lock:
                self._append(clean)
                self.status = "streaming"
                if kind == "encoder":
                    self._update_age(clean)

    def packet(self, after):
        with self.lock:
            first = self.rows[0][0] if self.rows else self.sequence + 1
            rows = [r for n, r in self.rows if n > after][:256]
            begin = max(first, after + 1)
            return {
                "generation": self.generation,
                "latest": self.sequence,
                "cursor": begin + len(rows) - 1 if rows else self.sequence,
                "lost": after < first - 1,
                "state": self.status,
                "rows": rows,
                "age_ms": None
                if self.last is None
                else round((time.monotonic() - self.last) * 1000),
                "bad_lines": self.bad_lines,
            }


def handler(feed):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            url = urlsplit(self.path)
            if url.path == "/api/frames":
                try:
                    value = int(parse_qs(url.query).get("after", ["0"])[0])
                    if value < 0:
                        raise ValueError
                except ValueError:
                    self.send_error(400)
                    return
                data = json.dumps(feed.packet(value), allow_nan=False).encode()
                mime = "application/json"
            else:
                name = "index.html" if url.path == "/" else url.path.removeprefix("/")
                if name not in ASSETS:
                    self.send_error(404)
                    return
                data = (ROOT / name).read_bytes()
                mime = ASSETS[name]
            self.send_response(200)
            self.send_header("Content-Type", mime + "; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            try:
                self.wfile.write(data)
            except (ConnectionResetError, BrokenPipeError):
                pass

        def log_message(self, *_):
            pass

    return Handler


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", type=int, default=8765)
    p.add_argument(
        "--ssh", metavar="USER@MAIX", help="open one SSH connection to the MaixCAM2"
    )
    p.add_argument(
        "--app-dir", default=".", help="deployed app directory on the camera"
    )
    p.add_argument(
        "--journal",
        help="follow the active remote mission log instead of opening the UART",
    )
    args = p.parse_args()
    if args.journal and not args.ssh:
        p.error("--journal requires --ssh")
    if args.ssh and not re.fullmatch(r"(?:[\w.-]+@)?[\w\[\]:][\w.\[\]:-]*", args.ssh):
        p.error("use an SSH host or user@host")
    feed = Feed()
    proc = None
    server = ThreadingHTTPServer(("127.0.0.1", args.port), handler(feed))
    try:
        stream = sys.stdin
        if args.ssh:
            cmd = f"cd {shlex.quote(args.app_dir)} && "
            cmd += (
                "exec tail -n 0 -f -- " + shlex.quote(args.journal)
                if args.journal
                else "exec python3 -u -m rescue_vision.encoder_stream"
            )
            proc = subprocess.Popen(
                ["ssh", "-T", "-o", "ConnectTimeout=8", args.ssh, cmd],
                stdout=subprocess.PIPE,
                text=True,
                encoding="utf-8",
                errors="replace",
            )
            stream = proc.stdout

        def read():
            try:
                feed.read(stream)
            finally:
                failed = proc is not None and proc.wait() != 0
                with feed.lock:
                    if feed.status != "missing_counts":
                        feed.status = "source_error" if failed else "ended"

        threading.Thread(target=read, daemon=True).start()
        print(f"http://127.0.0.1:{server.server_port}/   Ctrl-C 结束", flush=True)
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        if proc and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()


if __name__ == "__main__":
    main()
