"""Multi-objective evolution with NSGA-II: safety versus control effort.

Objectives (both minimised, mean over the training throws):
    f1  safety cost   = 100 · collision + 10 · false alarm   (as in flydrone.fitness)
    f2  control effort = ∫|a|² dt

All individuals are compared on the same training throws (common random numbers), so the
ranking is consistent across generations. The final front is then re-tested on held-out
throws; ``pareto.png`` shows the held-out collision rate against effort.

Usage:
    python scripts/pareto.py --sim toy                                   # ~2 min
    python scripts/pareto.py --sim pybullet --generations 30 --out results/pybullet
"""

from __future__ import annotations

import argparse
import csv
import json
from dataclasses import asdict
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from flydrone.circuits.looming import PARAM_NAMES, LoomingParams, from_unit_vector, to_unit_vector
from flydrone.evolution import TEST_SEED, run_batch, test_report
from flydrone.fitness import COLLISION_COST, FALSE_ALARM_COST

TRAIN_SEED = 4242


def objectives(args) -> tuple[float, float]:
    x, n, sim = args
    results = run_batch(from_unit_vector(x), TRAIN_SEED, n, sim)
    safety = np.mean([COLLISION_COST * r.collided + FALSE_ALARM_COST * r.false_alarm
                      for r in results])
    effort = np.mean([r.energy for r in results])
    return float(safety), float(effort)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", choices=["toy", "pybullet"], default="toy")
    ap.add_argument("--generations", type=int, default=40)
    ap.add_argument("--popsize", type=int, default=24)
    ap.add_argument("--episodes", type=int, default=40, help="training throws (fixed set)")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--test-episodes", type=int, default=400)
    ap.add_argument("--reference", type=Path, default=None,
                    help="CMA-ES best_params.json to mark on the plot")
    ap.add_argument("--out", type=Path, default=Path("results"))
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    from pymoo.algorithms.moo.nsga2 import NSGA2
    from pymoo.core.evaluator import Evaluator
    from pymoo.core.problem import Problem
    from pymoo.core.termination import NoTermination
    from pymoo.problems.static import StaticProblem

    n_var = len(PARAM_NAMES)
    problem = Problem(n_var=n_var, n_obj=2, xl=np.zeros(n_var), xu=np.ones(n_var))
    rng = np.random.default_rng(0)
    # Seed the first population with the hand-tuned circuit plus random individuals.
    x_init = rng.random((args.popsize, n_var))
    x_init[0] = to_unit_vector(LoomingParams())
    algo = NSGA2(pop_size=args.popsize, sampling=x_init, eliminate_duplicates=True)
    algo.setup(problem, termination=NoTermination(), seed=1, verbose=False)

    with Pool(args.workers) as pool:
        for gen in range(args.generations):
            pop = algo.ask()
            xs = pop.get("X")
            F = np.array(pool.map(objectives, [(x, args.episodes, args.sim) for x in xs]))
            Evaluator().eval(StaticProblem(problem, F=F), pop)
            algo.tell(infills=pop)
            front = algo.opt.get("F")
            print(f"gen {gen:3d}  front size {len(front):3d}  "
                  f"min safety {front[:, 0].min():6.2f}  min effort {front[:, 1].min():7.1f}",
                  flush=True)

        opt = algo.opt
        xs, F = opt.get("X"), opt.get("F")
        # One solution per distinct objective pair (e.g. many "never fire" duplicates).
        _, keep = np.unique(np.round(F, 6), axis=0, return_index=True)
        xs, F = xs[keep], F[keep]
        order = np.argsort(F[:, 1])
        xs, F = xs[order], F[order]

        rows = []
        for x, f in zip(xs, F, strict=True):
            p = from_unit_vector(x)
            m = test_report(p, TEST_SEED, args.test_episodes, args.sim, pool)
            rows.append({"train_safety": f[0], "train_effort": f[1], **{
                f"test_{k}": v for k, v in m.items()}, **asdict(p)})
        ref = None
        if args.reference is not None:
            ref = test_report(LoomingParams(**json.loads(args.reference.read_text())),
                              TEST_SEED, args.test_episodes, args.sim, pool)
        hand = test_report(LoomingParams(), TEST_SEED, args.test_episodes, args.sim, pool)

    with open(args.out / "pareto.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(6, 4.2))
    eff = [r["test_mean_energy"] for r in rows]
    col = [100 * r["test_collision_rate"] for r in rows]
    fa = [100 * r["test_false_alarm_rate"] for r in rows]
    ax.plot(eff, col, "o-", color="#2b6cb0", label="NSGA-II front: collisions")
    ax.plot(eff, fa, "s--", color="#dd6b20", alpha=0.7, label="NSGA-II front: false alarms")
    if hand["mean_energy"] < 10 * max(eff):
        ax.plot(hand["mean_energy"], 100 * hand["collision_rate"], "kx", ms=9,
                label="Hand-tuned circuit (collisions)")
    else:  # far off the scale: say so instead of squashing the front
        ax.text(0.98, 0.5, f"Hand-tuned circuit (not shown):\n{hand['collision_rate']:.0%} "
                f"collisions, effort {hand['mean_energy']:.0f}", transform=ax.transAxes,
                ha="right", fontsize=8)
    if ref is not None:
        ax.plot(ref["mean_energy"], 100 * ref["collision_rate"], "*", color="#2f855a", ms=14,
                label="CMA-ES best (collisions)")
    ax.set_xlabel("Control effort ∫|a|² dt (held-out mean)")
    ax.set_ylabel("Rate on held-out throws (%)")
    sim_txt = {"toy": "toy simulator", "pybullet": "PyBullet Crazyflie"}[args.sim]
    ax.set_title(f"Safety vs effort trade-off ({sim_txt})")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(args.out / "pareto.png", dpi=130)
    print(f"front of {len(rows)} solutions -> {args.out / 'pareto.csv'}, {args.out / 'pareto.png'}")


if __name__ == "__main__":
    main()
