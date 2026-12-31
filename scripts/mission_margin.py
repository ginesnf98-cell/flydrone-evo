"""Do the mission results depend on the detector, or on when it was tuned to fire?

    python scripts/mission_margin.py

Makes the engineering rule and the filtered fly circuit fire a little earlier than evolution
chose (higher time-to-contact threshold, lower giant-fiber threshold) and flies new missions.
Prints a table and writes it to results/mission/margin.md.
"""

from __future__ import annotations

from dataclasses import replace
from multiprocessing import Pool
from pathlib import Path

import numpy as np
from mission import detectors

SEED = 33_000_000  # not used anywhere else
MISSIONS = 150  # per evolved detector
FRONTS = Path("results/fronts/fronts.json")
CHANGES = {"Compass + engineering reflex": ("tau_threshold", (1.0, 1.1, 1.2, 1.35)),
           "Compass + fly reflex, filtered and gated": ("threshold", (1.0, 0.95, 0.9, 0.8))}


def fly(job):
    from flydrone.sim.mission import fly_mission
    from flydrone.sim.pybullet_env import PyBulletThrowEnv

    name, field, factor, evolution = job
    params = detectors(FRONTS, evolution=evolution)[name]
    params = replace(params, **{field: getattr(params, field) * factor})
    env = PyBulletThrowEnv()
    rows = []
    for s in range(SEED, SEED + MISSIONS):
        goal = float(np.random.default_rng(s + 77).uniform(-np.pi, np.pi))
        r = fly_mission(env, params, goal, s, 60.0)
        rows.append((r.survived, r.escapes, r.throws))
    env.close()
    return (name, field, factor), np.sum(rows, axis=0)


def main() -> None:
    jobs = [(n, f, x, e) for n, (f, xs) in CHANGES.items() for x in xs for e in (0, 1)]
    total: dict = {}
    with Pool(4) as pool:
        for key, row in pool.imap(fly, jobs):
            total[key] = total.get(key, 0) + row
    lines = [f"{2 * MISSIONS} missions of 60 s per row, evolution seeds 0 and 1.", "",
             "| Controller | Change | Missions survived | Escapes per ball |", "|---|---|---|---|"]
    lines += [f"| {n} | {f} × {x:g} | {a / (2 * MISSIONS):.0%} | {b / c:.0%} |"
              for (n, f, x), (a, b, c) in total.items()]
    text = "\n".join(lines) + "\n"
    Path("results/mission/margin.md").write_text(text)
    print(text)


if __name__ == "__main__":
    main()
