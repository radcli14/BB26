"""Check that the browser's Kalman filter gives the same answers as the board's, on simulated drives.

    pip install numpy mujoco-core playwright && playwright install chromium
    python tests/compare.py [robots]

Set MUJOCO_JS to an unpacked @mujoco/mujoco npm package to run without internet.
"""
import functools
import http.server
import os
import sys
import threading
from collections import deque
from pathlib import Path

import numpy as np
from playwright.sync_api import sync_playwright

from simulate import EquationModel, KalmanFilter, MuJoCoModel, drive, take

ASSETS = Path(__file__).resolve().parent.parent / "assets"
RUN = """async ([name, steps]) => {
  const { Tracker } = await import("/filter/tracker.js");
  const t = await Tracker.create();
  await t.setModel(name);
  const out = [], t0 = performance.now();
  for (const s of steps) { t.filter.update(...s); const q = t.filter.state(); out.push([q.x, q.y, q.yaw, q.speed]); }
  return { out, values: Object.values(t.filter.values()), ms: (performance.now() - t0) / steps.length };
}"""


class Quiet(http.server.SimpleHTTPRequestHandler):
    def log_message(self, *a):
        pass


def main(robots):
    server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), functools.partial(Quiet, directory=str(ASSETS)))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    ok = True
    with sync_playwright() as p:
        browser = p.chromium.launch()
        page = browser.new_page()
        if os.environ.get("MUJOCO_JS"):
            page.route("https://cdn.jsdelivr.net/npm/@mujoco/**", lambda r: r.fulfill(
                path=Path(os.environ["MUJOCO_JS"]) / r.request.url.rsplit("/", 1)[1], headers={"access-control-allow-origin": "*"}))
        page.goto(f"http://127.0.0.1:{server.server_port}/filter/settings.json")
        for seed in range(robots):
            truth, samples, _ = drive(seed)
            waiting, steps = deque(s for s in samples if s), []
            while len(waiting) >= 2:                 # pairs, without the catching up that depends on timing
                pair = deque([waiting.popleft(), waiting[0]])
                s = take(pair)
                if not pair:
                    waiting.popleft()
                steps.append(s)
            for name, model in (("equations", EquationModel()), ("mujoco", MuJoCoModel())):
                f, mine = KalmanFilter(model), []
                for s in steps:
                    f.update(*s)
                    q = f.state()
                    mine.append([q["x"], q["y"], q["yaw"], q["speed"]])
                js = page.evaluate(RUN, [name, [[s[0], list(s[1]), *(v.tolist() for v in s[2:])] for s in steps]])
                off = np.abs(np.array(mine) - np.array(js["out"])).max(0)
                learned = np.abs(np.array(js["values"]) / np.array(list(f.values().values())) - 1).max()
                good = off[:2].max() < 1e-3 and off[2] < 2e-3 and off[3] < 1e-3
                ok &= bool(good)
                print(f"robot {seed} {name:10} largest difference: position {1e3 * off[:2].max():.2g} mm, heading {np.degrees(off[2]):.2g} deg, "
                      f"speed {1e3 * off[3]:.2g} mm/s, learned values {100 * learned:.2g}%   browser {js['ms']:.2f} ms per update   {'ok' if good else 'DIFFERENT'}")
        browser.close()
    server.shutdown()
    return ok


if __name__ == "__main__":
    sys.exit(0 if main(int(sys.argv[1]) if len(sys.argv) > 1 else 3) else 1)
