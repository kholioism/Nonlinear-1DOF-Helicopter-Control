"""Web GUI: stdlib HTTP server + Server-Sent Events. No extra packages.

The control loop runs in its own process (pinned to CPU3); this process only serves the
page, relays button presses / gain changes to the loop and streams telemetry to browsers.
With core="c" that process is the C controller pi_c/build/heli_ctl (see c_bridge.py).
Open http://<pi-ip>:8080 from a laptop or phone on the same network.
"""
from __future__ import annotations

import collections
import json
import math
import multiprocessing as mp
import os
import queue
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import unquote

from ..runtime import control_process

STATIC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "static")


def _clean(o):
    if isinstance(o, float):
        return None if math.isnan(o) or math.isinf(o) else round(o, 5)
    if isinstance(o, dict):
        return {k: _clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_clean(v) for v in o]
    return o


class Hub:
    """Collects telemetry from the control process for all connected browsers."""

    def __init__(self, tel_q):
        self.tel_q = tel_q
        self.samples = collections.deque(maxlen=6000)
        self.idx = 0
        self.status = {}
        self.status_ver = 0
        self.cv = threading.Condition()
        threading.Thread(target=self._pump, daemon=True).start()

    def _pump(self):
        while True:
            try:
                kind, data = self.tel_q.get(timeout=0.5)
            except queue.Empty:
                continue
            except (EOFError, OSError):
                return
            with self.cv:
                if kind == "sample":
                    self.idx += 1
                    self.samples.append((self.idx, _clean(data)))
                else:
                    self.status = _clean(data)
                    self.status_ver += 1
                self.cv.notify_all()

    def since(self, idx):
        with self.cv:
            return [s for i, s in self.samples if i > idx], self.idx


def make_handler(hub: Hub, cmd_q, log_dir: str):
    class H(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *a):  # keep the console quiet
            pass

        def _send(self, code, body: bytes, ctype="application/json", extra=None):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            p = self.path.split("?")[0]
            if p in ("/", "/index.html"):
                with open(os.path.join(STATIC, "index.html"), "rb") as f:
                    return self._send(200, f.read(), "text/html; charset=utf-8")
            if p == "/api/status":
                return self._send(200, json.dumps(hub.status).encode())
            if p == "/api/logs":
                files = sorted((f for f in os.listdir(log_dir) if f.endswith(".csv")), reverse=True) \
                    if os.path.isdir(log_dir) else []
                return self._send(200, json.dumps(files[:50]).encode())
            if p.startswith("/logs/"):
                name = os.path.basename(unquote(p[6:]))
                path = os.path.join(log_dir, name)
                if not os.path.isfile(path):
                    return self._send(404, b"not found", "text/plain")
                with open(path, "rb") as f:
                    return self._send(200, f.read(), "text/csv",
                                      {"Content-Disposition": f'attachment; filename="{name}"'})
            if p == "/favicon.ico":
                return self._send(204, b"", "image/x-icon")
            if p == "/events":
                return self._events()
            self._send(404, b"not found", "text/plain")

        def do_POST(self):
            if self.path != "/api/cmd":
                return self._send(404, b"{}")
            n = int(self.headers.get("Content-Length", 0))
            try:
                c = json.loads(self.rfile.read(n) or b"{}")
                cmd_q.put(c)
                self._send(200, b'{"ok":true}')
            except Exception as e:  # noqa: BLE001
                self._send(400, json.dumps({"error": str(e)}).encode())

        def _events(self):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "keep-alive")
            self.end_headers()
            idx, ver = hub.idx, -1
            try:
                while True:
                    samples, idx = hub.since(idx)
                    msg = {"samples": samples}
                    if hub.status_ver != ver:
                        ver = hub.status_ver
                        msg["status"] = hub.status
                    self.wfile.write(b"data: " + json.dumps(msg).encode() + b"\n\n")
                    self.wfile.flush()
                    time.sleep(0.05)
            except (BrokenPipeError, ConnectionResetError, OSError):
                return

    return H


def serve(cfg: dict, sim: bool, core: str = "python"):
    from ..config import PI_DIR
    log_dir = cfg["log"]["dir"]
    if not os.path.isabs(log_dir):
        log_dir = os.path.join(PI_DIR, log_dir)
    if core == "c":
        from .c_bridge import CCore
        cmd_q, tel_q = queue.Queue(), queue.Queue(maxsize=2000)
        backend = CCore(cfg, sim, cmd_q, tel_q)
        log_dir = os.path.join(PI_DIR, "logs")          # heli_ctl writes <repo>/pi/logs
    else:
        ctx = mp.get_context("spawn")
        cmd_q, tel_q, stop_evt = ctx.Queue(), ctx.Queue(maxsize=2000), ctx.Event()
        proc = ctx.Process(target=control_process, args=(cfg, sim, cmd_q, tel_q, stop_evt), daemon=True)
        proc.start()
    hub = Hub(tel_q)
    srv = ThreadingHTTPServer((cfg["gui"]["host"], cfg["gui"]["port"]), make_handler(hub, cmd_q, log_dir))
    srv.daemon_threads = True
    print(f"GUI on http://{cfg['gui']['host']}:{cfg['gui']['port']}  ({'SIM' if sim else cfg['link']['port']}"
          f"{', C core' if core == 'c' else ''})  Ctrl-C to quit")
    try:
        srv.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        if core == "c":
            backend.close()
        else:
            stop_evt.set()
            proc.join(timeout=2)
        srv.server_close()
