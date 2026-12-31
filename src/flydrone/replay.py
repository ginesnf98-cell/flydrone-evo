"""Evolve detectors on recorded signals: thousands of times cheaper, same answer.

Until a controller fires, the drone just hovers. What the eye sees up to that moment therefore
does not depend on the controller's parameters, and the whole throw is decided by *when* it
fires. So we can:

1. record the eye's signals once per throw, with a drone that never escapes;
2. simulate, once per throw, what happens if the drone escapes at each of a grid of times;
3. score any controller by replaying the signals, finding its firing time and looking up the
   outcome.

This makes it cheap to compare controllers over the whole trade-off between collisions and
false alarms, instead of at the one point that a weighted cost picks. The escape manoeuvre is
fixed, so only the *detectors* are compared. One approximation remains: the outcome table uses
the true side the object comes from, not the one the noisy eye reports;
``scripts/fronts.py`` checks the chosen controllers again in the full simulator.
"""

from __future__ import annotations

from dataclasses import dataclass
from types import SimpleNamespace

import numpy as np

from flydrone.circuits import FilteredLoomingParams, LoomingParams
from flydrone.evolution import SENSOR_NOISE, get_runner_kwargs, make_scenarios

ESCAPE = {"escape_accel": 3.8, "escape_time": 0.55}  # the strongest tested that never crashed
LEADS = np.round(np.arange(0.30, 2.51, 0.05), 2)  # s before closest approach; no throw lasts longer
AFTER = 0.8  # s that every throw goes on after its closest approach (toy.make_scenario)


@dataclass
class Recording:
    signals: np.ndarray  # (ticks, throws, 3): theta, dtheta, omega
    length: np.ndarray  # ticks recorded in every throw (it ends if the object hits)
    impact: np.ndarray  # s, time of closest approach
    threat: np.ndarray
    hit: np.ndarray  # (throws, leads): collided if the escape starts LEADS before impact
    dt: float


class _FireAt:
    """Controller that fires at a given tick, whatever it sees."""

    def __init__(self, tick: int):
        self.p, self.tick, self.n = SimpleNamespace(**ESCAPE), max(1, tick), 0

    def step(self, theta, dtheta, omega, dt):
        self.n += 1
        since = (self.n - self.tick) * dt
        return {"fired_now": self.n == self.tick, "escaping": 0 <= since < self.p.escape_time}


def record_part(args) -> tuple:
    """Signals of throws ``part::parts`` of the set drawn from ``seed`` (for a Pool)."""
    from flydrone.sim import pybullet_env as pe

    sim, seed, n, part, parts = args
    env, rng, out = pe.PyBulletThrowEnv(), np.random.default_rng((seed, part)), []
    for s in make_scenarios(seed, n)[part::parts]:
        trace: list = []
        env.run_episode(LoomingParams(threshold=1e9), s, sensor_noise=SENSOR_NOISE, rng=rng,
                        **get_runner_kwargs(sim),
                        probe=lambda eye, sig, out, clear, t=trace: t.append(sig))
        out.append(np.array(trace, np.float32))
    dt = env.dt
    env.close()
    return out, dt


def outcomes_part(args) -> np.ndarray:
    """Hit or not for every threat of the part and every firing time in LEADS."""
    from flydrone.sim import pybullet_env as pe

    seed, n, part, parts = args
    env, rows = pe.PyBulletThrowEnv(), []
    original, pe.make_circuit = pe.make_circuit, lambda controller: controller
    for s in make_scenarios(seed, n)[part::parts]:
        # Very early escapes matter too: the drone can swing back into the ball's path.
        ticks = [max(1, round((s.duration - AFTER - lead) / env.dt)) for lead in LEADS]
        done = {k: env.run_episode(_FireAt(k), s).collided for k in set(ticks) if s.threat}
        rows.append([done.get(k, False) for k in ticks])
    pe.make_circuit = original
    env.close()
    return np.array(rows)


def outcomes(pool, seed: int, n: int, parts: int = 8) -> np.ndarray:
    hit = np.empty((n, len(LEADS)), bool)
    for i, rows in enumerate(pool.map(outcomes_part, [(seed, n, i, parts) for i in range(parts)])):
        hit[i::parts] = rows
    return hit


def record(pool, sim: str, seed: int, n: int, hit: np.ndarray, parts: int = 8) -> Recording:
    traces: list = [None] * n
    jobs = [(sim, seed, n, i, parts) for i in range(parts)]
    done = pool.map(record_part, jobs)
    for i, (part, _) in enumerate(done):
        traces[i::parts] = part
    scenarios = make_scenarios(seed, n)
    length = np.array([len(t) for t in traces])
    signals = np.zeros((length.max(), n, 3), np.float32)
    for i, t in enumerate(traces):
        signals[: len(t), i] = t
    return Recording(signals, length, np.array([s.duration - AFTER for s in scenarios]),
                     np.array([s.threat for s in scenarios]), hit, done[0][1])


def firing_tick(params, rec: Recording) -> np.ndarray:
    """First tick at which the controller fires in every throw (-1 = never).

    Vectorised over throws; ``tests/test_replay.py`` checks it against the circuits' ``step``.
    """
    p, dt = params, rec.dt
    ticks, n, _ = rec.signals.shape
    theta, dtheta, omega = np.moveaxis(rec.signals, 2, 0)
    fired = np.full(n, -1)
    if isinstance(p, FilteredLoomingParams):
        k = dt / max(p.tau_in, dt)
        smooth, now = np.empty((ticks, n, 2)), np.zeros((n, 2))
        for i in range(ticks):
            now += k * (rec.signals[i, :, 1:] - now)
            smooth[i] = now
        dtheta, omega = smooth[..., 0], smooth[..., 1]
    if isinstance(p, LoomingParams):
        z = np.clip(p.size_slope * (theta - p.size_mid) - p.opponency * omega, -60, 60)
        drive = p.w_size / (1 + np.exp(-z))
        if p.w_speed:
            lc4 = np.tanh(np.maximum(dtheta, 0) / p.speed_scale)
            drive = drive + p.w_speed * lc4 / (1 + getattr(p, "lc4_opponency", 0.0) * omega)
        v, k = np.zeros(n), dt / p.tau_gf
        for i in range(ticks):
            v += k * (drive[i] - v)
            fired[(v >= p.threshold) & (fired < 0) & (i < rec.length)] = i
    else:
        k = dt / max(p.tau_filter, dt)
        rate, drift = np.zeros(n), np.zeros(n)
        for i in range(ticks):
            rate += k * (dtheta[i] - rate)
            drift += k * (omega[i] - drift)
            fired[(theta[i] >= p.theta_min) & (rate > 1e-9) & (drift <= p.bearing_rate_max)
                  & (theta[i] <= p.tau_threshold * rate) & (fired < 0) & (i < rec.length)] = i
    return fired


def score(params, rec: Recording) -> tuple[float, float]:
    """(collision rate on threats, false-alarm rate on near misses)."""
    tick = firing_tick(params, rec)
    lead = rec.impact - tick * rec.dt
    column = np.clip(np.round((lead - LEADS[0]) / (LEADS[1] - LEADS[0])), 0, len(LEADS) - 1)
    hit = rec.hit[np.arange(len(tick)), column.astype(int)] | (lead < LEADS[0] - 0.025)
    hit = np.where(tick >= 0, hit, True)
    return float(hit[rec.threat].mean()), float((tick >= 0)[~rec.threat].mean())
