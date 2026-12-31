"""A stricter evolution protocol, used for the fly-versus-engineering study.

The first runs (``evolution.run_cmaes``) had three weaknesses:

* a single CMA-ES run can settle in the "escape from everything" local optimum;
* several evolved parameters ended against their search bounds, so the bounds, not the
  data, were choosing them;
* the final parameters were never compared with alternatives before the test.

Here every variant gets the same number of simulated throws, spent like this:

1. ``restarts`` independent CMA-ES runs, the first from the hand-tuned parameters and the
   others from random points (32,400 throws in total, as many as one original run).
   Positive parameters are searched on a log scale within wide bounds. Throws are
   fresh every generation.
2. The final mean of every run is scored on the same validation throws; the best one wins.
3. Only that one is scored on the held-out test throws, which nothing else ever sees.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass

import numpy as np

from flydrone.circuits import MODELS, load_params
from flydrone.evolution import TEST_SEED, run_batch, test_report
from flydrone.fitness import episode_cost

VALIDATION_SEED = 555_555

# (low, high, log scale). Wider than the original bounds wherever a solution sat on one.
_ESCAPE = {"escape_accel": (0.3, 12.0, True), "escape_time": (0.1, 1.5, True)}
SPACES: dict[str, dict[str, tuple[float, float, bool]]] = {
    "fly": {
        "w_size": (0.0, 5.0, False),
        "w_speed": (0.0, 5.0, False),
        "size_mid": (0.005, 1.0, True),
        "size_slope": (1.0, 300.0, True),
        "opponency": (0.0, 60.0, False),
        "speed_scale": (0.05, 50.0, True),
        "tau_gf": (0.005, 0.3, True),
        "threshold": (0.05, 5.0, True),
        **_ESCAPE,
    },
    "fly_filtered": {
        "tau_in": (0.005, 0.3, True),
        "lc4_opponency": (0.0, 60.0, False),
    },
    "ttc": {
        "tau_threshold": (0.05, 3.0, True),
        "bearing_rate_max": (0.005, 10.0, True),
        "theta_min": (0.001, 1.0, True),
        "tau_filter": (0.005, 0.3, True),
        **_ESCAPE,
    },
}

_FLY = SPACES["fly"]  # same ranges as the plain circuit; the escape stays last
SPACES["fly_filtered"] = {**{k: v for k, v in _FLY.items() if k not in _ESCAPE},
                          **SPACES["fly_filtered"], **_ESCAPE}


@dataclass(frozen=True)
class Variant:
    label: str
    model: str
    fixed: tuple[tuple[str, float], ...] = ()


VARIANTS = {
    "fly": Variant("Fly circuit (LPLC2 + LC4)", "fly"),
    "fly_no_lc4": Variant("Fly circuit without LC4", "fly", (("w_speed", 0.0), ("speed_scale", 1.0))),
    "fly_no_opponency": Variant("Fly circuit without opponency", "fly", (("opponency", 0.0),)),
    "ttc": Variant("Engineering rule (time to contact + bearing rate)", "ttc"),
}
# Used by scripts/fronts.py --why: what does the fly circuit lack, what makes the rule good?
WHY_VARIANTS = {
    "fly_smooth": Variant("Fly circuit + input filter", "fly_filtered", (("lc4_opponency", 0.0),)),
    "fly_smooth_gated": Variant("Fly circuit + input filter + drift inhibits LC4", "fly_filtered"),
    "ttc_raw": Variant("Engineering rule without its filter", "ttc", (("tau_filter", 0.005),)),
}
ALL_VARIANTS = {**VARIANTS, **WHY_VARIANTS}


def free_params(variant: str) -> list[str]:
    v = ALL_VARIANTS[variant]
    return [k for k in SPACES[v.model] if k not in dict(v.fixed)]


def decode(variant: str, x: np.ndarray):
    """Unit-cube vector of the free parameters -> parameter object."""
    v = ALL_VARIANTS[variant]
    values = dict(v.fixed)
    for name, u in zip(free_params(variant), np.clip(x, 0.0, 1.0), strict=True):
        lo, hi, log = SPACES[v.model][name]
        values[name] = float(lo * (hi / lo) ** u) if log else float(lo + u * (hi - lo))
    return load_params(values)


def encode(variant: str, params) -> np.ndarray:
    v, d = ALL_VARIANTS[variant], asdict(params)
    out = []
    for name in free_params(variant):
        lo, hi, log = SPACES[v.model][name]
        out.append(np.log(d[name] / lo) / np.log(hi / lo) if log else (d[name] - lo) / (hi - lo))
    return np.clip(np.array(out), 0.0, 1.0)


def _cost(args) -> float:
    variant, x, seed, n, sim = args
    return float(np.mean([episode_cost(r) for r in run_batch(decode(variant, x), seed, n, sim)]))


def evolve(pool, variant: str, sim: str, seed: int, restarts: int = 3, generations: int = 30,
           popsize: int = 12, episodes: int = 30, validation: int = 400,
           test: int = 1000) -> dict:
    """Run the whole protocol for one variant and one seed; returns a JSON-ready record."""
    import cma

    rng = np.random.default_rng(1_000 + seed)
    runs = []
    for r in range(restarts):
        x0 = (encode(variant, MODELS[ALL_VARIANTS[variant].model][0]()) if r == 0
              else rng.uniform(0.1, 0.9, len(free_params(variant))))
        es = cma.CMAEvolutionStrategy(x0, 0.25, {
            "bounds": [0.0, 1.0], "seed": 1 + seed * 100 + r, "popsize": popsize, "verbose": -9})
        history = []
        for gen in range(generations):
            throws = 20_000_000 + seed * 100_000 + r * 1_000 + gen  # same for every variant
            xs = es.ask()
            costs = pool.map(_cost, [(variant, x, throws, episodes, sim) for x in xs], chunksize=1)
            es.tell(xs, costs)
            history.append(float(np.median(costs)))
        x = np.asarray(es.result.xfavorite)
        parts = pool.map(_cost, [(variant, x, VALIDATION_SEED + i, validation // 8, sim)
                                 for i in range(8)])
        runs.append({"validation_cost": float(np.mean(parts)), "x": x.tolist(),
                     "median_cost": history})
    best = min(runs, key=lambda r: r["validation_cost"])
    params = decode(variant, best["x"])
    return {
        "variant": variant, "sim": sim, "seed": seed, "params": asdict(params),
        "budget": {"restarts": restarts, "generations": generations, "popsize": popsize,
                   "episodes": episodes},
        "validation_costs": [r["validation_cost"] for r in runs],
        "median_cost": best["median_cost"],
        "test": test_report(params, TEST_SEED, test, sim, pool),
    }
