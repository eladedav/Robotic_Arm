"""Quick headless check of the envelope scanner (coarse 90 deg step)."""

import json
import sys

from PySide6.QtCore import QCoreApplication

from envelope_scan import EnvelopeScanThread
from sim_view import default_urdf_path

app = QCoreApplication(sys.argv)
results = {}

thread = EnvelopeScanThread(default_urdf_path(), -180.0, 180.0, 90.0)
thread.log_message.connect(lambda m: print("LOG:", m))
thread.progress.connect(lambda d, t: print(f"PROGRESS: {d}/{t}"))


def on_done(json_path, csv_path, n_points, n_collisions):
    results.update(json_path=json_path, csv_path=csv_path,
                   n_points=n_points, n_collisions=n_collisions)
    app.quit()


thread.finished_scan.connect(on_done)
thread.finished.connect(app.quit)
thread.start()
app.exec()
thread.wait(5000)

print("RESULT:", results)
if results.get("json_path"):
    with open(results["json_path"], encoding="utf-8") as f:
        data = json.load(f)
    print("meta:", data["meta"])
    pts = data["points"]
    hits = [p for p in pts if p["collision"]]
    print(f"points={len(pts)} collisions={len(hits)}")
    print("sample clear:", next(p for p in pts if not p["collision"]))
    if hits:
        print("sample hit:", hits[0])
