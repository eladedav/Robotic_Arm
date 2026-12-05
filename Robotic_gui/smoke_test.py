"""Quick self-test: fake firmware server + ArmClient + GUI construction.

Not part of the app; run manually with: python smoke_test.py
"""

import json
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer
from urllib.parse import parse_qs, urlparse

from api_client import ArmClient, ValidationError


class FakeFirmware(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def _send(self, code, body):
        data = body.encode()
        self.send_response(code)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        parsed = urlparse(self.path)
        q = {k: v[0] for k, v in parse_qs(parsed.query).items()}
        path = parsed.path
        if path == "/state":
            self._send(200, json.dumps({"state": 1, "faults": 0,
                                        "pos_deg": [0.0, 10.5, -5.2, 0.0],
                                        "moving": False}))
        elif path == "/uptime":
            self._send(200, json.dumps({"uptime_ms": 61000, "uptime_s": 61,
                                        "d": 0, "h": 0, "m": 1, "s": 1}))
        elif path == "/stop":
            self._send(200, "STOPPING")
        elif path == "/estop":
            self._send(200, "ESTOP")
        elif path == "/rotate":
            if "rpm" not in q:
                self._send(400, "Missing rpm")
            else:
                self._send(200, "OK")
        elif path == "/cmd":
            self._send(200, "OK")
        elif path == "/home":
            if q.get("joint") not in ("0", "1", "2", "3"):
                self._send(400, "Invalid joint")
            else:
                self._send(200, "OK")
        elif path == "/setpos":
            if "deg" in q or "steps" in q:
                self._send(200, "OK")
            else:
                self._send(400, "Missing deg or steps")
        elif path == "/jog_start":
            if q.get("dir") not in ("R", "L") or "rpm" not in q:
                self._send(400, "Missing dir/rpm")
            else:
                self._send(200, "OK")
        elif path == "/jog_stop":
            self._send(200, "OK")
        elif path == "/movej":
            if "rpm" not in q:
                self._send(400, "Missing rpm")
            else:
                self._send(200, "OK")
        elif path == "/locked":
            self._send(403, "Motion not allowed (safety state)")
        else:
            self._send(404, "not found")


def main():
    server = HTTPServer(("127.0.0.1", 0), FakeFirmware)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    client = ArmClient(f"http://127.0.0.1:{server.server_port}")

    r = client.uptime()
    assert r.ok and r.json["uptime_s"] == 61, r
    r = client.state()
    assert r.ok and r.json["pos_deg"] == [0.0, 10.5, -5.2, 0.0], r
    r = client.stop()
    assert r.ok and r.text == "STOPPING", r
    r = client.estop()
    assert r.ok and r.text == "ESTOP", r
    r = client.rotate(0, "l", 90, 12)      # lowercase dir gets normalized
    assert r.ok and "dir=L" in r.url and "rpm=12" in r.url, r
    r = client.cmd(3, -200, 10)
    assert r.ok and "axis=3" in r.url and "steps=-200" in r.url, r
    r = client.home(1)
    assert r.ok and "joint=1" in r.url, r
    r = client.setpos(0, deg=45.5)
    assert r.ok and "deg=45.5" in r.url and "steps" not in r.url, r
    r = client.setpos(2, steps=-100)
    assert r.ok and "steps=-100" in r.url, r
    r = client.jog_start(1, "R", 20)
    assert r.ok and "joint=1" in r.url and "dir=R" in r.url and "rpm=20" in r.url, r
    r = client.jog_stop(1)
    assert r.ok and "joint=1" in r.url, r
    r = client.jog_stop()
    assert r.ok and "joint" not in r.url, r
    r = client.movej(10, 5, -3, 0, 2)
    assert r.ok and "rpm=10" in r.url and "j0=5" in r.url and "j1=-3" in r.url, r

    # 403 safety lock surfaces as a safety message, not an exception.
    r = client._get("/locked")
    assert not r.ok and r.status_code == 403 and "SAFETY LOCK" in r.message, r

    for bad in (lambda: client.rotate(5, "R", 10, 10),
                lambda: client.rotate(0, "X", 10, 10),
                lambda: client.rotate(0, "R", 0, 10),
                lambda: client.rotate(0, "R", 10, 0),
                lambda: client.jog_start(0, "R", 0),
                lambda: client.setpos(0),
                lambda: client.setpos(0, deg=1.0, steps=1),
                lambda: client.movej(10, 0, 0, 0, 0)):
        try:
            bad()
            raise AssertionError("validation should have failed")
        except ValidationError:
            pass

    # Unreachable host -> transport error, no exception.
    dead = ArmClient("http://127.0.0.1:1", timeout=0.5)
    r = dead.state()
    assert not r.ok and r.error is not None, r

    server.shutdown()
    print("API client: all checks passed")

    # GUI: construct the window and close it after 1.5 s.
    from PySide6.QtCore import QTimer
    from PySide6.QtWidgets import QApplication
    import gui
    app = QApplication([])
    window = gui.MainWindow(enable_sim=False)
    window.show()
    QTimer.singleShot(1500, app.quit)
    app.exec()
    print("GUI: window constructed and event loop ran")


if __name__ == "__main__":
    main()
