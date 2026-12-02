"""
server.py - the control panel's web server (task T5b, SPEC 12).

Uses only Python's built-in http.server (nothing new to install in the container).
It runs in its own threads, so the mission loops never wait for a browser.

Addresses (the page's buttons call exactly these; so does t5b_panel_drive.py):
  GET  /                the page (index.html, with the current status built in so it
                        draws at once)
  GET  /api/status      everything the page shows, as JSON. Rebuilt at most once every
                        status_cache_s, however many browsers ask (cached).
  POST /api/radio       {"name": "ber", "value": 1e-4}: change one radio setting. Calls
                        radio.Medium.set_param. Unknown names and out-of-range values
                        are refused with HTTP 400 and a plain-English message.
  POST /api/start       "Start mission" (only when panel.wait_for_start is true)
  POST /api/recall      "Recall": asks the GCS agent to flood RECALL
  GET  /images/<file>   a report image as received by the GCS
  POST /api/kill        {"drone": NAME}: T7r2 kill switch (test harness): that drone's radio
                        goes off and it fails (mission.kill_mode). Logged.

Every accepted change is written to events.jsonl with its sim time ("panel_change",
then "radio_param" when the radio applies it at its next tick).
"""

import json
import math
import mimetypes
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "index.html")


class Panel:
    """The control panel. The runner gives it functions to call; it holds no mission
    state of its own.

    pcfg            the 'panel' block of mission.yaml
    status_fn()     -> dict, the status to show (built by mission/panel/status.py)
    set_param(n, v) the radio's set_param (raises ValueError with a message if refused)
    request_start() / request_recall()  -> (accepted, message), from the GCS agent
    images_dir      where the GCS saved the report images
    clock()         the common sim clock (for the event log)
    log             logs.RunLog (or None)
    """

    def __init__(self, pcfg, status_fn, set_param, request_start, request_recall, images_dir,
                 clock, log=None, kill=None):
        self.pcfg = pcfg
        self._status_fn, self._set_param = status_fn, set_param
        self._start, self._recall = request_start, request_recall
        self.images_dir, self.clock, self.log = images_dir, clock, log
        self._kill = kill                  # T7r2: kill(name) -> (ok, message), or None
        self._cache, self._cache_wall = None, 0.0
        self._cache_lock = threading.Lock()
        self.requests = {"status": 0, "page": 0, "image": 0, "radio": 0, "start": 0, "recall": 0, "kill": 0}
        self.status_build_s = 0.0          # total wall time spent building the status
        self.httpd = None

    # ----- what the addresses do (also called directly by the tests) --------------
    def status(self):
        """The status, rebuilt at most once every status_cache_s (wall seconds: this is
        about how much work the browser causes, not about mission timing)."""
        with self._cache_lock:
            now = time.monotonic()
            if self._cache is None or now - self._cache_wall >= self.pcfg["status_cache_s"]:
                t = time.perf_counter()
                st = self._status_fn()
                st["poll_ms"] = self.pcfg["poll_ms"]
                self._cache = json.dumps(st, default=_json_default).encode()
                self.status_build_s += time.perf_counter() - t
                self._cache_wall = now
            return self._cache

    def change_param(self, body):
        """POST /api/radio. Returns (HTTP code, reply dict)."""
        if not isinstance(body, dict) or "name" not in body or "value" not in body:
            return 400, {"ok": False, "error": 'send JSON like {"name": "ber", "value": 0.0001}'}
        name, value = body["name"], body["value"]
        if isinstance(value, bool):
            return 400, {"ok": False, "error": f"value for {name} must be a number, not {value}"}
        try:
            value = float(value)
        except (TypeError, ValueError):
            return 400, {"ok": False, "error": f"value for {name} must be a number, got {value!r}"}
        if not math.isfinite(value):
            return 400, {"ok": False, "error": f"value for {name} must be a finite number"}
        try:
            self._set_param(name, value)          # radio.Medium.set_param checks name and range
        except ValueError as exc:
            return 400, {"ok": False, "error": str(exc)}
        if self.log:
            self.log.event(self.clock(), "panel_change", source="panel", param=name, value=value)
        return 200, {"ok": True, "message": f"{name} = {value:g} (applied at the radio's next tick)"}

    def press(self, which):
        """POST /api/start or /api/recall. Returns (HTTP code, reply dict)."""
        ok, msg = (self._start if which == "start" else self._recall)()
        if self.log:
            self.log.event(self.clock(), "panel_button", source="panel", button=which, accepted=ok,
                           message=msg)
        return (200 if ok else 409), {"ok": ok, "message" if ok else "error": msg}

    def kill(self, body):
        """POST /api/kill (T7r2 kill switch). Returns (HTTP code, reply dict)."""
        if self._kill is None:
            return 409, {"ok": False, "error": "no kill switch in this run"}
        if not isinstance(body, dict) or not isinstance(body.get("drone"), str):
            return 400, {"ok": False, "error": 'send JSON like {"drone": "ardupilot_iris_gimbal_3"}'}
        ok, msg = self._kill(body["drone"])
        if self.log:
            self.log.event(self.clock(), "panel_kill", source="panel", drone=body["drone"], accepted=ok, message=msg)
        return (200 if ok else 409), {"ok": ok, "message" if ok else "error": msg}

    def page(self):
        with open(PAGE, encoding="utf-8") as f:
            html = f.read()
        # Build the current status into the page so it draws without waiting for the
        # first poll (also makes headless-browser screenshots complete).
        initial = self.status().decode().replace("</", "<\\/")
        return html.replace("/*INITIAL_STATUS*/null", initial).encode()

    def image(self, name):
        """A report image, by file name only (no folders: nothing else can be read)."""
        if name != os.path.basename(name) or name.startswith("."):
            return None, None
        path = os.path.join(self.images_dir, name)
        if not os.path.isfile(path):
            return None, None
        with open(path, "rb") as f:
            return f.read(), mimetypes.guess_type(name)[0] or "application/octet-stream"

    # ----- the server -----------------------------------------------------------
    def start(self, port=None):
        """Start serving in a background thread. port=0 picks a free port (tests).
        Returns the port used."""
        panel = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):         # no line per request on the console
                pass

            def _send(self, code, body, ctype="application/json"):
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def _json(self, code, obj):
                self._send(code, json.dumps(obj).encode())

            def do_GET(self):
                path = self.path.split("?")[0]
                if path in ("/", "/index.html"):
                    panel.requests["page"] += 1
                    self._send(200, panel.page(), "text/html; charset=utf-8")
                elif path == "/api/status":
                    panel.requests["status"] += 1
                    self._send(200, panel.status())
                elif path.startswith("/images/"):
                    panel.requests["image"] += 1
                    data, ctype = panel.image(path[len("/images/"):])
                    if data is None:
                        self._json(404, {"ok": False, "error": "no such image"})
                    else:
                        self._send(200, data, ctype)
                else:
                    self._json(404, {"ok": False, "error": f"unknown address {path}"})

            def do_POST(self):
                path = self.path.split("?")[0]
                n = int(self.headers.get("Content-Length") or 0)
                raw = self.rfile.read(n) if n else b""
                if path == "/api/radio":
                    panel.requests["radio"] += 1
                    try:
                        body = json.loads(raw or b"null")
                    except ValueError:
                        return self._json(400, {"ok": False, "error": "the request body is not valid JSON"})
                    self._json(*panel.change_param(body))
                elif path == "/api/kill":
                    panel.requests["kill"] += 1
                    try:
                        body = json.loads(raw or b"null")
                    except ValueError:
                        return self._json(400, {"ok": False, "error": "the request body is not valid JSON"})
                    self._json(*panel.kill(body))
                elif path in ("/api/start", "/api/recall"):
                    which = path.rsplit("/", 1)[1]
                    panel.requests[which] += 1
                    self._json(*panel.press(which))
                else:
                    self._json(404, {"ok": False, "error": f"unknown address {path}"})

        self.httpd = ThreadingHTTPServer((self.pcfg["host"], self.pcfg["port"] if port is None else port), Handler)
        self.httpd.daemon_threads = True
        threading.Thread(target=self.httpd.serve_forever, name="panel", daemon=True).start()
        return self.httpd.server_address[1]

    def stop(self):
        if self.httpd:
            self.httpd.shutdown()
            self.httpd.server_close()


def _json_default(v):
    if isinstance(v, float) and not math.isfinite(v):
        return None
    if isinstance(v, (set, frozenset, tuple)):
        return list(v)
    return str(v)
