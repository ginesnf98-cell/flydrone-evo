"""Tune the looming-escape circuit with CMA-ES on the toy or the PyBullet simulator.

Usage (from the repo root, inside your virtualenv):
    python scripts/evolve.py --generations 60 --workers 4                 # toy sim, ~1 min
    python scripts/evolve.py --sim pybullet --generations 80 --out results/pybullet \
        --transfer-params results/best_params.json                      # Crazyflie, ~40 min

Outputs (in --out, default results/):
    best_params.json   evolved parameters
    history.csv        per-generation best / mean cost
    summary.md         held-out comparison table (paste into README)
"""

from __future__ import annotations

import argparse
import csv
import json
from dataclasses import asdict
from multiprocessing import Pool
from pathlib import Path

from flydrone import evolution
from flydrone.circuits import MODELS, load_params
from flydrone.evolution import TEST_SEED, run_cmaes, test_report

SIM_NAMES = {
    "toy": "toy simulator", "pybullet": "PyBullet Crazyflie simulator",
    "toy-noisy": "toy simulator, noisy drift",
    "pybullet-noisy": "PyBullet Crazyflie simulator, noisy drift",
    "toy-eye": "toy simulator, vision from pixels",
    "pybullet-eye": "PyBullet Crazyflie simulator, vision from pixels",
    "pybullet-eye6000": "PyBullet Crazyflie simulator, vision from 6000 pixels",
}


def write_summary(rows: dict[str, dict[str, float]], n: int, sim: str) -> str:
    lines = [
        f"Held-out test: {n} random throws (~70% on collision course), {SIM_NAMES[sim]}"
        + (", with wind and payload disturbances." if evolution.DISTURBANCES else "."),
        "",
        "| Controller | Collision rate (threats) | False alarms (near misses) | Crashes "
        "| Mean effort | Cost |",
        "|---|---|---|---|---|---|",
    ]
    for name, m in rows.items():
        lines.append(
            f"| {name} | {m['collision_rate']:.1%} | {m['false_alarm_rate']:.1%} "
            f"| {m['crash_rate']:.1%} | {m['mean_energy']:.1f} | {m['cost']:.2f} |"
        )
    return "\n".join(lines)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", choices=list(SIM_NAMES), default="toy")
    ap.add_argument("--model", choices=list(MODELS), default="fly",
                    help="fly = LPLC2/LC4/GF circuit; ttc = engineering time-to-contact baseline")
    ap.add_argument("--generations", type=int, default=60)
    ap.add_argument("--popsize", type=int, default=None, help="default: CMA-ES rule 4+3ln(n)")
    ap.add_argument("--episodes", type=int, default=40, help="throws per fitness evaluation")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--test-episodes", type=int, default=1000)
    ap.add_argument("--out", type=Path, default=Path("results"))
    ap.add_argument("--transfer-params", type=Path, default=None,
                    help="also test these parameters unchanged (e.g. toy-evolved on PyBullet)")
    ap.add_argument("--x0", type=Path, default=None,
                    help="start point (params JSON), e.g. toy-evolved params; default hand-tuned")
    ap.add_argument("--disturbances", action="store_true",
                    help="domain randomisation: wind and payload in training and test throws")
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    evolution.set_disturbances(args.disturbances)  # before the pool (workers inherit it)

    with Pool(args.workers) as pool:
        x0 = load_params(json.loads(args.x0.read_text())) if args.x0 else None
        best, history = run_cmaes(pool, args.sim, args.generations, args.episodes,
                                  seed=args.seed, popsize=args.popsize, x0=x0, model=args.model)
        (args.out / "best_params.json").write_text(json.dumps(asdict(best), indent=2))
        with open(args.out / "history.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["generation", "best_cost", "mean_cost"])
            w.writerows(history)

        what = {"fly": "circuit", "ttc": "TTC baseline"}[args.model]
        candidates: dict[str, object | None] = {
            "Hover controller only": None,
            f"Hand-tuned {what}": MODELS[args.model][0](),
        }
        if args.transfer_params is not None:
            candidates["Transferred parameters, unchanged"] = load_params(
                json.loads(args.transfer_params.read_text()))
        candidates[f"Evolved {what}"] = best
        rows = {name: test_report(p, TEST_SEED, args.test_episodes, args.sim, pool)
                for name, p in candidates.items()}

    summary = write_summary(rows, args.test_episodes, args.sim)
    (args.out / "summary.md").write_text(summary + "\n")
    print("\n" + summary)
    print("\nEvolved parameters:", json.dumps(asdict(best), indent=2))


if __name__ == "__main__":
    main()
