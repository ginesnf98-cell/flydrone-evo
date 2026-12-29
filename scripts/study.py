"""Fly circuit versus engineering rule, several seeds, same budget (see flydrone.protocol).

    python scripts/study.py --sim toy-eye --seeds 0 1 2 3 4 5
    python scripts/study.py --sim pybullet-eye --seeds 0 1 2 3

Writes one JSON per variant and seed to results/study/<sim>/ and skips those already done,
so an interrupted study continues where it stopped. ``--report`` only prints the table.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from flydrone.evolution import SIMS
from flydrone.protocol import VARIANTS, evolve


def report(folder: Path) -> str:
    lines = ["| Controller | Seeds | Cost: median (min to max) | Collisions, median "
             "| False alarms, median | Seeds that escape from everything |",
             "|---|---|---|---|---|---|"]
    for name, v in VARIANTS.items():
        recs = [json.loads(f.read_text()) for f in sorted(folder.glob(f"{name}_seed*.json"))]
        if not recs:
            continue
        t = {k: np.array([r["test"][k] for r in recs])
             for k in ("cost", "collision_rate", "false_alarm_rate")}
        lines.append(
            f"| {v.label} | {len(recs)} | {np.median(t['cost']):.2f} "
            f"({t['cost'].min():.2f} to {t['cost'].max():.2f}) "
            f"| {np.median(t['collision_rate']):.1%} | {np.median(t['false_alarm_rate']):.1%} "
            f"| {int((t['false_alarm_rate'] > 0.9).sum())} |")
    return "\n".join(lines)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", choices=SIMS, required=True)
    ap.add_argument("--variants", nargs="+", choices=list(VARIANTS), default=list(VARIANTS))
    ap.add_argument("--seeds", nargs="+", type=int, default=[0, 1, 2, 3, 4])
    ap.add_argument("--restarts", type=int, default=3)
    ap.add_argument("--generations", type=int, default=30)
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--out", type=Path, default=Path("results/study"))
    ap.add_argument("--report", action="store_true")
    args = ap.parse_args()
    folder = args.out / args.sim
    folder.mkdir(parents=True, exist_ok=True)
    if not args.report:
        with Pool(args.workers) as pool:
            for seed in args.seeds:  # seed first: an interrupted study stays balanced
                for name in args.variants:
                    f = folder / f"{name}_seed{seed}.json"
                    if f.exists():
                        continue
                    t0 = time.time()
                    rec = evolve(pool, name, args.sim, seed, args.restarts, args.generations)
                    f.write_text(json.dumps(rec, indent=1))
                    print(f"{args.sim} {name} seed {seed}: cost {rec['test']['cost']:.2f} "
                          f"coll {rec['test']['collision_rate']:.1%} "
                          f"FA {rec['test']['false_alarm_rate']:.1%} ({time.time() - t0:.0f}s)",
                          flush=True)
    table = report(folder)
    (folder / "summary.md").write_text(table + "\n")
    print(table)


if __name__ == "__main__":
    # One BLAS thread per worker: the arrays are small and the workers already fill the CPU.
    if os.environ.get("OMP_NUM_THREADS") != "1":
        os.environ["OMP_NUM_THREADS"] = os.environ["OPENBLAS_NUM_THREADS"] = "1"
        os.execv(sys.executable, [sys.executable, *sys.argv])
    main()
