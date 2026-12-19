import json
import sys
from collections import Counter
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from run import tip_goal as ball_at  # noqa: E402

root = Path(sys.argv[1])
rows = [json.loads(line) for line in open(root / "capture/timing.jsonl")]
rows.sort(key=lambda r: r["received"])
recv = np.array([r["received"] for r in rows])
first = recv[0]
win = (recv >= first + 3) & (recv <= first + 27)
span = min(24, recv[-1] - first - 3)
win = (recv >= first + 3) & (recv <= first + 3 + span)
print(f"commands {len(rows)}  accepted {sum(r['accepted'] for r in rows)}")
print("rejections:", dict(Counter(r["error"] for r in rows if r.get("error"))))
print(f"command rate (steady) {win.sum() / span:.1f}/s")
plans = [json.loads(line) for line in open(root / "capture/plans.jsonl")]
ok = np.array([p["t"] for p in plans if not p["error"]])
ok = ok[(ok >= first + 3) & (ok <= first + 3 + span)]
print(
    f"plans applied (steady) {len(ok) / span:.1f}/s, failed {dict(Counter(p['error'] for p in plans if p['error']))}"
)
ages = [r["frame_age"] for r in rows if r.get("accepted")]
print(f"frame age of accepted commands: median {np.median(ages):.2f} s")
transit = [r["received"] - r["sent"] for r in rows]
print(
    f"tool->controller transit median {np.median(transit) * 1000:.0f} ms, max {max(transit) * 1000:.0f}"
)
ops = sorted((root / "capture").glob("sol-*.txt"))
print(f"operator processes {len(ops)}")
trace = json.load(open(root / "trace.json"))
t = np.array([x[0] for x in trace])
tip = np.array([x[1] for x in trace])
ball = np.array([ball_at(x) for x in t])
err = np.linalg.norm((tip - ball)[:, 1:], axis=1) * 1000
active = t > t[np.argmax(np.linalg.norm(tip[:, 1:] - tip[0, 1:], axis=1) > 0.003)]
print(
    f"tracking error while active: median {np.median(err[active]):.0f} mm, p90 {np.percentile(err[active], 90):.0f} mm"
)
dt = np.gradient(t)
vel = np.gradient(tip[:, 1:], t, axis=0)
acc = np.gradient(vel, t, axis=0)
jerk = np.gradient(acc, t, axis=0)
bv = np.gradient(ball[:, 1:], t, axis=0)
ba = np.gradient(bv, t, axis=0)
bj = np.gradient(ba, t, axis=0)


def rms(x):
    return float(np.sqrt(np.mean(np.sum(x[active] ** 2, axis=1))))


print(
    f"smoothness: tip accel RMS {rms(acc):.2f} m/s^2, jerk RMS {rms(jerk):.0f} m/s^3 (ball: {rms(ba):.2f}, {rms(bj):.1f})"
)
print(f"peak tip speed {np.max(np.linalg.norm(vel[active], axis=1)) * 1000:.0f} mm/s")
best = min(
    range(0, 150),
    key=lambda k: np.mean(np.linalg.norm((tip[k:] - ball[: len(ball) - k])[:, 1:], axis=1)),
)
print(f"best-fit lag of arm behind ball ~{best * 0.02:.2f} s")
