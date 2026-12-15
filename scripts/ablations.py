"""Ablations: which parts of the circuit matter? Evolve each variant with the same budget.

Variants (parameters fixed during evolution, everything else is evolved):
    full            all 10 parameters free
    no_opponency    opponency = 0   (LPLC2 cannot reject sideways drift)
    lplc2_only      w_speed = 0     (size channel only)
    lc4_only        w_size = 0      (expansion-speed channel only)

Each variant is evolved with ``--seeds`` different random seeds and tested on the same
held-out throws; the table reports mean ± std over seeds.

Usage:
    python scripts/ablations.py --sim toy --seeds 3                      # ~10 min
    python scripts/ablations.py --sim pybullet --seeds 1 --generations 50 --out results/pybullet
"""

from __future__ import annotations

import argparse
import json
from dataclasses import asdict
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from flydrone.evolution import TEST_SEED, run_cmaes, test_report

VARIANTS: dict[str, dict[str, float]] = {
    "full": {},
    "no_opponency": {"opponency": 0.0},
    "lplc2_only": {"w_speed": 0.0},
    "lc4_only": {"w_size": 0.0},
}
LABELS = {
    "full": "Full circuit (LPLC2 + LC4 + opponency)",
    "no_opponency": "No radial-motion opponency",
    "lplc2_only": "LPLC2 only (size)",
    "lc4_only": "LC4 only (expansion speed)",
}


def fmt(values: list[float], pct: bool) -> str:
    m, s = float(np.mean(values)), float(np.std(values))
    if pct:
        return f"{m:.1%}" if len(values) == 1 else f"{m:.1%} ± {s:.1%}"
    return f"{m:.2f}" if len(values) == 1 else f"{m:.2f} ± {s:.2f}"


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", choices=["toy", "pybullet"], default="toy")
    ap.add_argument("--generations", type=int, default=60)
    ap.add_argument("--episodes", type=int, default=40)
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--test-episodes", type=int, default=1000)
    ap.add_argument("--variants", nargs="*", default=list(VARIANTS))
    ap.add_argument("--out", type=Path, default=Path("results"))
    ap.add_argument("--resume", action="store_true",
                    help="keep the variants already in ablations.json and run only the rest")
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    raw: dict[str, list[dict]] = {}
    saved = args.out / "ablations.json"
    if args.resume and saved.exists():
        raw = {k: v for k, v in json.loads(saved.read_text()).items()
               if k in args.variants and len(v) == args.seeds}
        print("resuming; already done:", ", ".join(raw) or "nothing", flush=True)
    with Pool(args.workers) as pool:
        for name in args.variants:
            if name in raw:
                continue
            raw[name] = []
            for seed in range(args.seeds):
                print(f"== {name}, seed {seed}", flush=True)
                best, _ = run_cmaes(pool, args.sim, args.generations, args.episodes, seed=seed,
                                    fixed=VARIANTS[name], log=lambda s: None)
                m = test_report(best, TEST_SEED, args.test_episodes, args.sim, pool)
                raw[name].append({"seed": seed, "params": asdict(best), "metrics": m})
                print(f"   collisions {m['collision_rate']:.1%}  false alarms "
                      f"{m['false_alarm_rate']:.1%}  cost {m['cost']:.2f}", flush=True)
            # Save after every variant so a long run can be inspected (or resumed) midway.
            (args.out / "ablations.json").write_text(json.dumps(raw, indent=2))

    seeds_txt = f"{args.seeds} evolution seed" + ("s, mean ± std" if args.seeds > 1 else "")
    sim_txt = {"toy": "toy simulator", "pybullet": "PyBullet Crazyflie simulator"}[args.sim]
    lines = [
        f"Ablations, {sim_txt}: each variant evolved with the same budget ({args.generations} "
        f"generations × {args.episodes} throws), {seeds_txt}; held-out test on "
        f"{args.test_episodes} throws.",
        "",
        "| Variant | Collision rate (threats) | False alarms (near misses) | Crashes | Cost |",
        "|---|---|---|---|---|",
    ]
    for name in args.variants:
        ms = [r["metrics"] for r in raw[name]]
        lines.append(
            f"| {LABELS[name]} | {fmt([m['collision_rate'] for m in ms], True)} "
            f"| {fmt([m['false_alarm_rate'] for m in ms], True)} "
            f"| {fmt([m['crash_rate'] for m in ms], True)} | {fmt([m['cost'] for m in ms], False)} |"
        )
    table = "\n".join(lines)
    (args.out / "ablations.md").write_text(table + "\n")
    print("\n" + table)


if __name__ == "__main__":
    main()
