"""Red-dot reaction test for computer-use agents.

A red dot sits at a random spot. Clicking it removes it and shows a new one at another
random spot. Every dot and every click is logged with wall-clock times, so the time from
a dot appearing to the click that hits it is the agent's full see-decide-click loop.

  uv run python tools/dot_latency.py            # log goes to captures/dot-latency/
  uv run python tools/dot_latency.py --report captures/dot-latency/<file>.jsonl
"""

import argparse
import json
import math
import random
import statistics
import time
import tkinter as tk
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
W, H, R, MARGIN = 1000, 700, 28, 60


def report(path):
    rows = [json.loads(line) for line in open(path)]
    dots = {r["dot"]: r for r in rows if r["event"] == "dot"}
    clicks = [r for r in rows if r["event"] == "click"]
    hits = [c for c in clicks if c["hit"]]
    # The first dot is on screen before the agent starts, so skip it.
    lat = [c["t"] - dots[c["dot"]]["t"] for c in hits if c["dot"] > 0]
    misses = [c for c in clicks if not c["hit"]]
    print(f"{path}")
    print(f"dots hit {len(hits)}, missed clicks {len(misses)}")
    if lat:
        s = sorted(lat)

        def p(q):
            return s[min(len(s) - 1, int(q * len(s)))]

        print(
            f"appear -> hit  median {statistics.median(s):.2f} s  p10 {p(0.1):.2f}  "
            f"p90 {p(0.9):.2f}  min {s[0]:.2f}  max {s[-1]:.2f}  (n={len(s)})"
        )
        print(f"rate {len(s) / (hits[-1]['t'] - dots[1]['t']):.2f} dots/s" if len(s) > 1 else "")
    errs = [c["err_px"] for c in clicks]
    if errs:
        print(
            f"click distance from dot centre  median {statistics.median(errs):.1f} px (radius {R})"
        )


class App:
    def __init__(self, log):
        self.log = open(log, "a")
        self.root = tk.Tk()
        self.root.title("Red dot latency test")
        self.root.resizable(False, False)
        self.info = tk.Label(
            self.root,
            text="Click the red dot. A new one appears somewhere else as soon as you hit it.",
            font=("Helvetica", 16),
        )
        self.info.pack(pady=6)
        self.stats = tk.Label(self.root, text="hits 0", font=("Menlo", 14))
        self.stats.pack()
        self.canvas = tk.Canvas(self.root, width=W, height=H, bg="white", highlightthickness=0)
        self.canvas.pack()
        self.canvas.bind("<Button-1>", self.click)
        self.n = -1
        self.lat = []
        self.new_dot()

    def write(self, **row):
        self.log.write(json.dumps(row) + "\n")
        self.log.flush()

    def new_dot(self):
        self.n += 1
        x = random.randint(MARGIN, W - MARGIN)
        y = random.randint(MARGIN, H - MARGIN)
        self.canvas.delete("dot")
        self.canvas.create_oval(x - R, y - R, x + R, y + R, fill="red", outline="", tags="dot")
        self.canvas.update_idletasks()
        self.dot = (x, y, time.time())
        self.write(event="dot", dot=self.n, t=self.dot[2], x=x, y=y)

    def click(self, e):
        t = time.time()
        x, y, shown = self.dot
        err = math.hypot(e.x - x, e.y - y)
        hit = err <= R
        self.write(event="click", dot=self.n, t=t, x=e.x, y=e.y, err_px=round(err, 1), hit=hit)
        if not hit:
            return
        if self.n > 0:
            self.lat.append(t - shown)
        if self.lat:
            med = statistics.median(self.lat)
            self.stats.config(
                text=f"hits {len(self.lat)}   last {self.lat[-1]:.2f} s   median {med:.2f} s"
            )
        self.new_dot()


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--report")
    args = ap.parse_args()
    if args.report:
        report(args.report)
        return
    out = ROOT / "captures/dot-latency"
    out.mkdir(parents=True, exist_ok=True)
    log = out / time.strftime("%Y%m%d-%H%M%S.jsonl")
    print(log, flush=True)
    App(log).root.mainloop()


if __name__ == "__main__":
    main()
