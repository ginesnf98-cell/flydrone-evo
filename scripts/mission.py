"""Fly whole missions: hold a course with the compass circuit, dodge with the reflex.

    python scripts/mission.py --out results/mission

Uses the detectors evolved by scripts/fronts.py for "Geometry + noise" (5% collision budget,
evolution seed 0 unless told otherwise), unchanged: they were trained on a hovering drone and
here it is travelling.
"""

from __future__ import annotations

import argparse
import json
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from flydrone.circuits import load_params

MISSION_SEED = 32_000_000  # not used anywhere else


def detectors(path: Path, budget: float = 0.05, evolution: int = 0) -> dict:
    from fronts import choose

    runs = {(r["sim"], r["variant"], r["seed"]): r["front"] for r in json.loads(path.read_text())}
    found = {"Compass only, no reflex": None}
    for variant, name in (("fly", "Compass + fly reflex"),
                          ("fly_smooth_gated", "Compass + fly reflex, filtered and gated"),
                          ("ttc", "Compass + engineering reflex")):
        if ("pybullet-noisy", variant, evolution) in runs:
            best = choose(runs["pybullet-noisy", variant, evolution], budget)
            found[name] = load_params(best["params"])
    return found


def fly(args) -> list[dict]:
    from flydrone.sim.mission import fly_mission
    from flydrone.sim.pybullet_env import PyBulletThrowEnv

    name, params, seeds, duration = args
    env, rows = PyBulletThrowEnv(), []
    for s in seeds:
        goal = float(np.random.default_rng(s + 77).uniform(-np.pi, np.pi))
        r = fly_mission(env, params, goal, s, duration)
        rows.append({"controller": name, "seed": int(s), "survived": r.survived,
                     "crashed": r.crashed, "time": r.time, "throws": r.throws,
                     "escapes": r.escapes, "progress": r.progress,
                     "course_error_deg": float(np.degrees(r.course_error))})
    env.close()
    return rows


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fronts", type=Path, default=Path("results/fronts/fronts.json"))
    ap.add_argument("--missions", type=int, default=500)
    ap.add_argument("--evolution", type=int, default=0,
                    help="which of the evolution seeds in fronts.json the detectors come from")
    ap.add_argument("--duration", type=float, default=60.0)
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--out", type=Path, default=Path("results/mission"))
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    seeds = MISSION_SEED + np.arange(args.missions)
    controllers = detectors(args.fronts, evolution=args.evolution)
    jobs = [(n, p, part, args.duration) for n, p in controllers.items()
            for part in np.array_split(seeds, args.workers)]
    with Pool(args.workers) as pool:
        rows = [r for part in pool.imap(fly, jobs) for r in part]
    (args.out / "missions.json").write_text(json.dumps(rows) + "\n")

    lines = [f"{args.missions} missions of {args.duration:.0f} s on the Crazyflie, the same goals "
             "and random seeds for every row. About 70% of the balls are aimed at the drone.", "",
             "| Controller | Missions survived | Balls per hit or crash | Escapes per ball "
             "| Progress towards the goal, survivors (max "
             f"{0.8 * args.duration:.0f} m) | Final course error, survivors |",
             "|---|---|---|---|---|---|"]
    for name in controllers:
        mine = [r for r in rows if r["controller"] == name]
        ok = [r for r in mine if r["survived"]]
        lost, throws = len(mine) - len(ok), sum(r["throws"] for r in mine)
        far = f"{np.median([r['progress'] for r in ok]):.1f} m" if ok else "none survived"
        err = f"{np.median([r['course_error_deg'] for r in ok]):.0f}°" if ok else "none survived"
        lines.append(f"| {name} | {len(ok) / len(mine):.0%} | {throws / max(lost, 1):.1f} "
                     f"| {sum(r['escapes'] for r in mine) / throws:.0%} | {far} | {err} |")
    text = "\n".join(lines)
    (args.out / "summary.md").write_text(text + "\n")
    print(text)
    print("crashes:", {n: sum(r["crashed"] for r in rows if r["controller"] == n)
                       for n in controllers})


if __name__ == "__main__":
    main()
