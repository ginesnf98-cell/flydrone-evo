"""Tune the looming-escape circuit with CMA-ES on the toy simulator.

Usage (from the repo root, inside your virtualenv):
    python scripts/evolve.py --generations 60 --workers 4

Outputs (in --out, default results/):
    best_params.json   evolved parameters
    history.csv        per-generation best / mean cost
    summary.md         train vs held-out comparison table (paste into README)
"""

from __future__ import annotations

import argparse
import csv
import json
import time
from dataclasses import asdict
from multiprocessing import Pool
from pathlib import Path

import cma
import numpy as np

from flydrone.circuits.looming import LoomingParams, from_unit_vector, to_unit_vector
from flydrone.fitness import episode_cost, summarize
from flydrone.sim.toy import make_scenario, run_episode

SENSOR_NOISE = 0.002  # rad, added to angular size during training and test


def make_scenarios(seed: int, n: int):
    rng = np.random.default_rng(seed)
    return [make_scenario(rng) for _ in range(n)]


def evaluate(args) -> float:
    x, seed, n = args
    params = from_unit_vector(x)
    rng = np.random.default_rng(seed + 1)
    results = [
        run_episode(params, s, sensor_noise=SENSOR_NOISE, rng=rng)
        for s in make_scenarios(seed, n)
    ]
    return float(np.mean([episode_cost(r) for r in results]))


def test_report(params: LoomingParams | None, seed: int, n: int) -> dict[str, float]:
    rng = np.random.default_rng(seed + 1)
    return summarize(
        [run_episode(params, s, sensor_noise=SENSOR_NOISE, rng=rng) for s in make_scenarios(seed, n)]
    )


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--generations", type=int, default=60)
    ap.add_argument("--popsize", type=int, default=None, help="default: CMA-ES rule 4+3ln(n)")
    ap.add_argument("--episodes", type=int, default=40, help="throws per fitness evaluation")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--test-episodes", type=int, default=1000)
    ap.add_argument("--out", type=Path, default=Path("results"))
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    x0 = to_unit_vector(LoomingParams())
    opts = {"bounds": [0.0, 1.0], "seed": args.seed + 1, "verbose": -9}
    if args.popsize:
        opts["popsize"] = args.popsize
    es = cma.CMAEvolutionStrategy(x0, 0.2, opts)

    history = []
    t0 = time.time()
    with Pool(args.workers) as pool:
        for gen in range(args.generations):
            xs = es.ask()
            # Fresh throws every generation (common to all individuals) -> less overfitting.
            gen_seed = 10_000 + args.seed * 1_000 + gen
            costs = pool.map(evaluate, [(x, gen_seed, args.episodes) for x in xs])
            es.tell(xs, costs)
            history.append((gen, min(costs), float(np.mean(costs))))
            print(f"gen {gen:3d}  best {min(costs):7.3f}  mean {np.mean(costs):7.3f}  "
                  f"({time.time() - t0:5.0f}s)")

    best = from_unit_vector(es.result.xfavorite)
    (args.out / "best_params.json").write_text(json.dumps(asdict(best), indent=2))
    with open(args.out / "history.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["generation", "best_cost", "mean_cost"])
        w.writerows(history)

    # Held-out evaluation on throws never seen during evolution.
    test_seed = 999_999
    rows = {
        "Hover controller only": test_report(None, test_seed, args.test_episodes),
        "Hand-tuned circuit": test_report(LoomingParams(), test_seed, args.test_episodes),
        "Evolved circuit": test_report(best, test_seed, args.test_episodes),
    }
    lines = [
        f"Held-out test: {args.test_episodes} random throws (~70% on collision course), toy simulator.",
        "",
        "| Controller | Collision rate (threats) | False alarms (near misses) | Mean effort | Cost |",
        "|---|---|---|---|---|",
    ]
    for name, m in rows.items():
        lines.append(
            f"| {name} | {m['collision_rate']:.1%} | {m['false_alarm_rate']:.1%} "
            f"| {m['mean_energy']:.1f} | {m['cost']:.2f} |"
        )
    summary = "\n".join(lines)
    (args.out / "summary.md").write_text(summary + "\n")
    print("\n" + summary)
    print("\nEvolved parameters:", json.dumps(asdict(best), indent=2))


if __name__ == "__main__":
    main()
