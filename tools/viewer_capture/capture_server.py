#!/usr/bin/env python3
"""Local capture server for the Atlas 3D viewer (viewer/).

Serves a directory over HTTP and adds the endpoints the viewer calls when it is
opened with ?capture=... (see captureShot / captureFrames in viewer/main.js):

  GET  /__wait__              blocks until /__ready__ is hit; the viewer loads it as an
                              <img>, which holds the page's load event (and therefore
                              Firefox's --screenshot) until the frame is rendered
  GET  /__ready__             releases /__wait__
  GET  /__done__              writes OUT/DONE (end of a ?capture=frames run)
  POST /__frame__?name=NNN    body = PNG data URL -> OUT/NNN.png (?capture=frames)
  POST /__log__               body = text -> appended to OUT/console.log (page errors)

Bound to 127.0.0.1 only; it is a development tool, not a web server.

usage: capture_server.py ROOT OUT PORT
"""
import base64
import http.server
import os
import re
import sys
import threading
import urllib.parse

ROOT, OUT, PORT = sys.argv[1], sys.argv[2], int(sys.argv[3])
os.makedirs(OUT, exist_ok=True)
ready = threading.Event()
PIXEL_GIF = base64.b64decode("R0lGODlhAQABAIAAAAAAAP///yH5BAEAAAAALAAAAAABAAEAAAIBRAA7")


class Handler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *a, **k):
        super().__init__(*a, directory=ROOT, **k)

    def log_message(self, fmt, *args):
        with open(os.path.join(OUT, "access.log"), "a") as f:
            f.write((fmt % args) + "\n")

    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def _ok(self):
        self.send_response(204)
        self.end_headers()

    def do_GET(self):
        path = urllib.parse.urlparse(self.path).path
        if path == "/__wait__":
            ready.wait(timeout=120)
            ready.clear()
            self.send_response(200)
            self.send_header("Content-Type", "image/gif")
            self.send_header("Content-Length", str(len(PIXEL_GIF)))
            self.end_headers()
            self.wfile.write(PIXEL_GIF)
            return
        if path == "/__ready__":
            ready.set()
            return self._ok()
        if path == "/__done__":
            with open(os.path.join(OUT, "DONE"), "w") as f:
                f.write("ok")
            return self._ok()
        return super().do_GET()

    def do_POST(self):
        url = urllib.parse.urlparse(self.path)
        body = self.rfile.read(int(self.headers.get("Content-Length", 0)))
        if url.path == "/__frame__":
            name = urllib.parse.parse_qs(url.query).get("name", ["frame"])[0]
            if not re.fullmatch(r"[A-Za-z0-9_-]{1,64}", name):
                return self.send_error(400, "bad frame name")
            data = body.decode().split(",", 1)[1]
            with open(os.path.join(OUT, f"{name}.png"), "wb") as f:
                f.write(base64.b64decode(data))
            return self._ok()
        if url.path == "/__log__":
            with open(os.path.join(OUT, "console.log"), "a") as f:
                f.write(body.decode(errors="replace") + "\n")
            return self._ok()
        self.send_error(404)


http.server.ThreadingHTTPServer.allow_reuse_address = True
with http.server.ThreadingHTTPServer(("127.0.0.1", PORT), Handler) as srv:
    srv.serve_forever()
