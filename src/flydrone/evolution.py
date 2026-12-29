"""Shared evolution helpers: scenario sets, fitness evaluation, CMA-ES loop, held-out tests.

Used by ``scripts/evolve.py``, ``scripts/ablations.py`` and ``scripts/pareto.py``. Every
function that runs episodes takes ``sim`` (see SIMS) and is picklable, so it
can be sent to a ``multiprocessing.Pool``.
"""

from __future__ import annotations

import time
from collections.abc import Callable
from dataclasses import asdict
from functools import partial

import numpy as np

from flydrone.circuits import MODELS, decode, encode, param_names
from flydrone.fitness import episode_cost, summarize
from flydrone.sim.toy import EpisodeResult, add_disturbances, make_scenario

# "-noisy": the object's direction is measured with the same noise as its size (the plain
# simulators measure drift perfectly, which makes near misses unrealistically easy to reject).
# "-eye": vision from pixels, with the fruit fly's 1500 or with the given number.
SIMS = ("toy", "pybullet", "toy-noisy", "pybullet-noisy", "toy-eye", "pybullet-eye",
        "pybullet-eye6000")
SENSOR_NOISE = 0.002  # rad, added to angular size during training and test
TEST_SEED = 999_999  # held-out throws, never used during evolution

# Domain randomisation (wind + payload) for every scenario drawn by this module. Scripts set
# it with set_disturbances() *before* creating their multiprocessing pool, so forked
# workers inherit it.
DISTURBANCES = False


def set_disturbances(on: bool) -> None:
    global DISTURBANCES
    DISTURBANCES = bool(on)


def get_runner_kwargs(sim: str) -> dict[str, float]:
    """What the suffix of ``sim`` changes in ``run_episode``."""
    sight = sim.partition("-")[2]
    if sight == "noisy":
        return {"bearing_noise": SENSOR_NOISE}
    if sight:
        return {"eye": int(sight.removeprefix("eye") or 0) or True}
    return {}


def get_runner(sim: str) -> Callable[..., EpisodeResult]:
    """Return the ``run_episode`` function of the chosen simulator (imported lazily).

    Suffixes change what the circuit sees, see SIMS.
    """
    if sim not in SIMS:
        raise ValueError(f"unknown simulator {sim!r}")
    if kwargs := get_runner_kwargs(sim):
        return partial(get_runner(sim.partition("-")[0]), **kwargs)
    if sim == "toy":
        from flydrone.sim.toy import run_episode
    elif sim == "pybullet":
        from flydrone.sim.pybullet_env import run_episode
    else:
        raise ValueError(f"unknown simulator {sim!r}")
    return run_episode


def make_scenarios(seed: int, n: int):
    rng = np.random.default_rng(seed)
    scenarios = [make_scenario(rng) for _ in range(n)]
    if DISTURBANCES:  # own generator: the throws stay identical with and without
        drng = np.random.default_rng(seed + 7_777_777)
        scenarios = [add_disturbances(s, drng) for s in scenarios]
    return scenarios


def expand(x_free: np.ndarray, fixed: dict[str, float] | None, model: str = "fly") -> np.ndarray:
    """Insert fixed parameters (given in real units) into a vector of the free ones."""
    if not fixed:
        return np.asarray(x_free, dtype=float)
    bounds = MODELS[model][1]
    full, it = [], iter(np.asarray(x_free, dtype=float))
    for name in param_names(model):
        if name in fixed:
            lo, hi = bounds[name]
            full.append((fixed[name] - lo) / (hi - lo))
        else:
            full.append(next(it))
    return np.array(full)


def free_names(fixed: dict[str, float] | None, model: str = "fly") -> list[str]:
    return [n for n in param_names(model) if not fixed or n not in fixed]


def run_batch(params, seed: int, n: int, sim: str) -> list[EpisodeResult]:
    run_episode = get_runner(sim)
    rng = np.random.default_rng(seed + 1)
    return [run_episode(params, s, sensor_noise=SENSOR_NOISE, rng=rng)
            for s in make_scenarios(seed, n)]


def evaluate(args) -> float:
    """Mean cost of the unit-cube vector ``x`` on ``n`` throws drawn from ``seed``."""
    x, seed, n, sim, fixed, model = args
    results = run_batch(decode(model, expand(x, fixed, model)), seed, n, sim)
    return float(np.mean([episode_cost(r) for r in results]))


def _run_chunk(args) -> list[EpisodeResult]:
    params, scenarios, seed, sim = args
    run_episode = get_runner(sim)
    rng = np.random.default_rng(seed)
    return [run_episode(params, s, sensor_noise=SENSOR_NOISE, rng=rng) for s in scenarios]


def test_report(
    params, seed: int, n: int, sim: str = "toy", pool=None
) -> dict[str, float]:
    """Held-out metrics. With a pool, the throws are split into chunks run in parallel."""
    scenarios = make_scenarios(seed, n)
    if pool is None:
        results = _run_chunk((params, scenarios, seed + 1, sim))
    else:
        chunks = [(params, scenarios[i::8], seed + 1 + i, sim) for i in range(8)]
        results = [r for part in pool.map(_run_chunk, chunks) for r in part]
    return summarize(results)


def run_cmaes(
    pool,
    sim: str,
    generations: int,
    episodes: int,
    seed: int = 0,
    popsize: int | None = None,
    fixed: dict[str, float] | None = None,
    x0=None,
    log: Callable[[str], None] = print,
    model: str = "fly",
) -> tuple[object, list[tuple[int, float, float]]]:
    """CMA-ES over the free parameters. Fresh throws each generation (less overfitting)."""
    import cma

    start = encode(x0 if x0 is not None else MODELS[model][0]())
    keep = [i for i, n in enumerate(param_names(model)) if not fixed or n not in fixed]
    opts = {"bounds": [0.0, 1.0], "seed": seed + 1, "verbose": -9}
    if popsize:
        opts["popsize"] = popsize
    es = cma.CMAEvolutionStrategy(start[keep], 0.2, opts)

    history = []
    t0 = time.time()
    for gen in range(generations):
        xs = es.ask()
        gen_seed = 10_000 + seed * 1_000 + gen
        costs = pool.map(evaluate, [(x, gen_seed, episodes, sim, fixed, model) for x in xs])
        es.tell(xs, costs)
        history.append((gen, float(min(costs)), float(np.mean(costs))))
        log(f"gen {gen:3d}  best {min(costs):7.3f}  mean {np.mean(costs):7.3f}  "
            f"({time.time() - t0:5.0f}s)")
    best = decode(model, expand(es.result.xfavorite, fixed, model))
    return best, history


def params_dict(p) -> dict[str, float]:
    return asdict(p)
