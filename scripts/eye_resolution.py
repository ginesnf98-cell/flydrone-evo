"""How sharp must the eye be? Reaction time the drone needs vs time the eye gives it.

    python scripts/eye_resolution.py --out results/eye_resolution

Two measurements on the Crazyflie simulator, without any evolved circuit:

* **needed**: an oracle fires a fixed time before impact; how often is the drone still hit?
  (Whether it recovers from the escape afterwards is another matter: see flydrone.replay.)
* **available**: with the drone just hovering, how well does the eye's drift signal separate
  threats from near misses at each moment before closest approach? (area under the ROC curve:
  0.5 = coin toss, 1 = perfect), for eyes with different numbers of pixels.
"""

from __future__ import annotations

import argparse
import csv
from multiprocessing import Pool
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from flydrone.circuits import LoomingParams
from flydrone.evolution import make_scenarios

LEADS = (0.8, 0.7, 0.6, 0.55, 0.5, 0.45, 0.4, 0.3, 0.2)  # s before impact
PIXELS = (750, 1500, 3000, 6000, 12000)
ESCAPES = ((2.0, 1.2), (3.8, 1.0), (7.0, 0.6))  # acceleration (m/s^2), duration (s)
DRIFT_TAU = 0.05  # s, low-pass on the drift before comparing
SEED = 4_242  # not used by evolution, validation or test


class _Oracle:
    """Fires at a given tick, whatever it sees."""

    def __init__(self, accel: float, time: float, tick: int):
        self.p = SimpleNamespace(escape_accel=accel, escape_time=time)
        self.tick, self.n = max(1, tick), 0

    def step(self, theta, dtheta, omega, dt):
        self.n += 1
        since = (self.n - self.tick) * dt
        return {"fired_now": self.n == self.tick, "escaping": 0 <= since < self.p.escape_time}


def needed(args) -> list:
    from flydrone.sim import pybullet_env as pe

    accel, time, lead, n = args
    env, hits = pe.PyBulletThrowEnv(), []
    original = pe.make_circuit
    pe.make_circuit = lambda oracle: oracle
    for s in make_scenarios(SEED, n):
        if s.threat:
            tick = round((s.duration - 0.8 - lead) / env.dt)
            hits.append(env.run_episode(_Oracle(accel, time, tick), s, settle=0).collided)
    pe.make_circuit = original
    env.close()
    return [accel, time, lead, float(np.mean(hits))]


def available(args) -> list:
    from flydrone.sim import pybullet_env as pe

    pixels, chunk, n = args
    env, rng, rows = pe.PyBulletThrowEnv(), np.random.default_rng(chunk), []
    for s in make_scenarios(SEED + chunk, n):
        trace = []
        env.run_episode(LoomingParams(threshold=1e9), s, rng=rng, eye=pixels,
                        probe=lambda eye, sig, out, clear, t=trace: t.append((sig[2], clear)))
        drift, clear = np.array(trace).T
        smooth, v = [], 0.0
        for d in drift:
            v += env.dt / DRIFT_TAU * (d - v)
            smooth.append(v)
        end = int(np.argmin(clear))
        rows.append([s.threat] + [smooth[max(0, end - round(lead / env.dt))] for lead in LEADS])
    env.close()
    return [pixels, rows]


def auc(threats: np.ndarray, misses: np.ndarray) -> float:
    """Probability that a random near miss drifts more than a random threat."""
    a, b = threats[:, None], misses[None]
    return float(np.mean(a < b) + 0.5 * np.mean(a == b))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, default=Path("results/eye_resolution"))
    ap.add_argument("--throws", type=int, default=400)
    ap.add_argument("--workers", type=int, default=4)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    with Pool(args.workers) as pool:
        hit = pool.map(needed, [(a, t, lead, args.throws) for a, t in ESCAPES for lead in LEADS],
                       chunksize=1)
        seen = pool.map(available, [(p, c, args.throws // 4) for p in PIXELS for c in range(4)],
                        chunksize=1)
    with open(args.out / "needed.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["escape_accel", "escape_time", "lead_s", "collision_rate"])
        w.writerows(hit)
    curves = {}
    with open(args.out / "available.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["pixels", "spacing_deg", "lead_s", "auc"])
        for p in PIXELS:
            rows = np.array([r for q, part in seen if q == p for r in part], float)
            threat = rows[:, 0] > 0.5
            curves[p] = [auc(rows[threat, i + 1], rows[~threat, i + 1])
                         for i in range(len(LEADS))]
            for lead, value in zip(LEADS, curves[p], strict=True):
                w.writerow([p, round(np.degrees(np.sqrt(4 * np.pi / p)), 2), lead, value])
            print(p, [f"{v:.2f}" for v in curves[p]], flush=True)
    for row in hit:
        print(row)

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, (top, bottom) = plt.subplots(2, 1, figsize=(7.5, 7), sharex=True)
    for p, shade in zip(PIXELS, np.linspace(0.35, 1.0, len(PIXELS)), strict=True):
        top.plot(LEADS, curves[p], "o-", ms=4, color=plt.cm.Blues(shade),
                 label=f"{p} pixels ({np.degrees(np.sqrt(4 * np.pi / p)):.1f}°)")
    top.set(ylabel="Threat or near miss? (AUC)", ylim=(0.45, 1.02),
            title="What the eye can tell, and when")
    top.legend(frameon=False, fontsize=8, loc="lower right")
    for (a, t), c in zip(ESCAPES, ("#2a9d8f", "#e9a23b", "#c8442f"), strict=True):
        ys = [r[3] for r in hit if (r[0], r[1]) == (a, t)]
        bottom.plot(LEADS, ys, "o-", ms=4, color=c, label=f"{a:g} m/s² for {t:g} s")
    bottom.set(xlabel="Time before impact (s)", ylabel="Hit despite firing then",
               title="What the drone needs to get out of the way", ylim=(-0.03, 1.03))
    bottom.legend(frameon=False, fontsize=8, loc="upper left")
    bottom.invert_xaxis()
    for ax in (top, bottom):
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(args.out / "eye_resolution.png", dpi=130)


if __name__ == "__main__":
    main()
