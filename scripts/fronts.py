"""Which detector is better? Whole trade-off between collisions and false alarms.

    python scripts/fronts.py --out results/fronts

For every kind of vision and every controller, NSGA-II evolves the detector's parameters on
recorded signals (see flydrone.replay), minimising collisions and false alarms at the same
time. Same budget for all, several seeds. For each collision budget, the parameters are chosen
on the training throws and scored on the held-out ones; the 5 % choices are then flown again in
the full simulator.
"""

from __future__ import annotations

import argparse
import json
from dataclasses import asdict
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from flydrone.evolution import TEST_SEED, test_report
from flydrone.protocol import ALL_VARIANTS, VARIANTS, decode, free_params
from flydrone.replay import ESCAPE, outcomes, record, score

SIGHTS = {"pybullet-noisy": "Geometry + noise", "pybullet-eye": "Eye, 1500 pixels (fly)",
          "pybullet-eye6000": "Eye, 6000 pixels"}
BUDGETS = (0.02, 0.05, 0.10)  # collision rates at which false alarms are compared
TRAIN_SEED = 424_242
COLORS = {"fly": "#2b6cb0", "fly_no_lc4": "#2a9d8f", "fly_no_opponency": "#9a9a9a",
          "ttc": "#d1495b", "fly_smooth": "#7b61c9", "fly_smooth_gated": "#e08a1e",
          "ttc_raw": "#e7a0ab"}
DATA: dict = {}  # filled before the pool is created, so forked workers inherit it


def controller(variant: str, x: np.ndarray):
    """Detector parameters from the unit cube; the escape is the same for everybody."""
    params = decode(variant, x)
    for name, value in ESCAPE.items():
        setattr(params, name, value)
    return params


def evolve(job) -> dict:
    from pymoo.algorithms.moo.nsga2 import NSGA2
    from pymoo.core.problem import ElementwiseProblem
    from pymoo.optimize import minimize

    sim, variant, seed, popsize, generations = job
    train, test = DATA[sim]
    n = len([k for k in free_params(variant) if k not in ESCAPE])  # the escape comes last

    def build(x):
        return controller(variant, np.append(x, [0.5, 0.5]))

    class Detector(ElementwiseProblem):
        def __init__(self):
            super().__init__(n_var=n, n_obj=2, xl=0.0, xu=1.0)

        def _evaluate(self, x, out, *args, **kwargs):
            out["F"] = score(build(x), train)

    r = minimize(Detector(), NSGA2(pop_size=popsize), ("n_gen", generations), seed=seed + 1)
    order = np.argsort(r.F[:, 0])
    front = [{"params": asdict(build(x)), "train": list(map(float, f)),
              "test": list(score(build(x), test))}
             for x, f in zip(np.atleast_2d(r.X)[order], r.F[order], strict=True)]
    return {"sim": sim, "variant": variant, "seed": seed, "front": front}


def choose(front: list[dict], budget: float) -> dict:
    """Fewest false alarms among those within the collision budget, on training throws."""
    ok = [p for p in front if p["train"][0] <= budget]
    return min(ok or front, key=lambda p: p["train"][1] if ok else p["train"][0])


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, default=Path("results/fronts"))
    ap.add_argument("--seeds", type=int, default=5)
    ap.add_argument("--throws", type=int, default=1000)
    ap.add_argument("--popsize", type=int, default=60)
    ap.add_argument("--generations", type=int, default=80)
    ap.add_argument("--variants", nargs="+", choices=list(ALL_VARIANTS), default=list(VARIANTS))
    ap.add_argument("--reuse", type=Path, nargs="*", default=[],
                    help="fronts.json files whose runs are added instead of evolved again")
    ap.add_argument("--workers", type=int, default=4)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    with Pool(args.workers) as pool:
        hits = [outcomes(pool, seed, args.throws) for seed in (TRAIN_SEED, TEST_SEED)]
        for sim in SIGHTS:
            DATA[sim] = [record(pool, sim, seed, args.throws, hit)
                         for seed, hit in zip((TRAIN_SEED, TEST_SEED), hits, strict=True)]
            print("recorded", sim, flush=True)
    jobs = [(sim, v, s, args.popsize, args.generations)
            for s in range(args.seeds) for sim in SIGHTS for v in args.variants]
    runs = [r for f in args.reuse for r in json.loads(f.read_text()) if r["seed"] < args.seeds]
    old = {(r["sim"], r["variant"], r["seed"]) for r in runs}
    jobs = [j for j in jobs if j[:3] not in old]
    shown = {v: ALL_VARIANTS[v] for v in ALL_VARIANTS if v in {j[1] for j in jobs} | {o[1] for o in old}}
    with Pool(args.workers) as pool:
        for run in pool.imap_unordered(evolve, jobs):
            runs.append(run)
            picks = [choose(run["front"], b)["test"] for b in BUDGETS]
            print(run["sim"], run["variant"], run["seed"],
                  [f"{c:.3f}/{f:.2f}" for c, f in picks], flush=True)
        runs.sort(key=lambda r: (r["sim"], r["variant"], r["seed"]))
        (args.out / "fronts.json").write_text(json.dumps(runs) + "\n")

        lines = ["Collisions / false alarms on held-out throws, median of "
                 f"{args.seeds} seeds (range of false alarms). Parameters chosen on training "
                 "throws for each collision budget.", ""]
        from flydrone.circuits import load_params

        for sim, label in SIGHTS.items():
            lines += [f"**{label}** (`{sim}`)", "",
                      "| Controller | " + " | ".join(f"Budget {b:.0%}" for b in BUDGETS)
                      + " | 5% choice in the full simulator (seed 0) |",
                      "|---" * (len(BUDGETS) + 2) + "|"]
            for v, info in shown.items():
                mine = [r for r in runs if (r["sim"], r["variant"]) == (sim, v)]
                cells = []
                for b in BUDGETS:
                    t = np.array([choose(r["front"], b)["test"] for r in mine])
                    cells.append(f"{np.median(t[:, 0]):.1%} / **{np.median(t[:, 1]):.0%}** "
                                 f"({t[:, 1].min():.0%} to {t[:, 1].max():.0%})")
                full = test_report(load_params(choose(mine[0]["front"], 0.05)["params"]),
                                   TEST_SEED, args.throws, sim, pool)
                cells.append(f"{full['collision_rate']:.1%} / {full['false_alarm_rate']:.0%}")
                lines.append(f"| {info.label} | " + " | ".join(cells) + " |")
            lines.append("")
    text = "\n".join(lines)
    (args.out / "summary.md").write_text(text)
    print(text)

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    grid = np.linspace(0, 0.3, 61)
    fig, axes = plt.subplots(1, 3, figsize=(12, 4.2), sharey=True)
    for ax, (sim, label) in zip(axes, SIGHTS.items(), strict=True):
        for v, info in shown.items():
            curves = []
            for r in runs:
                if (r["sim"], r["variant"]) == (sim, v):
                    t = np.array([p["test"] for p in r["front"]])
                    curves.append([t[t[:, 0] <= g, 1].min(initial=1.0) for g in grid])
            c = np.array(curves)
            ax.plot(grid * 100, np.median(c, 0) * 100, color=COLORS[v], lw=2, label=info.label)
            ax.fill_between(grid * 100, c.min(0) * 100, c.max(0) * 100, color=COLORS[v],
                            alpha=0.15, lw=0)
        ax.set(title=label, xlabel="Threats that hit the drone (%)", ylim=(0, 103), xlim=(0, 30))
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(alpha=0.25)
    axes[0].set_ylabel("Near misses that trigger an escape (%)")
    fig.legend(*axes[0].get_legend_handles_labels(), loc="lower center", ncol=4, frameon=False,
               fontsize=9)
    fig.tight_layout(rect=(0, 0.03 + 0.045 * (-(-len(shown) // 4)), 1, 1))
    fig.savefig(args.out / "fronts.png", dpi=130)


if __name__ == "__main__":
    main()
