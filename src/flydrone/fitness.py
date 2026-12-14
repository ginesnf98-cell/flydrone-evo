"""Fitness (cost) definition shared by every optimiser. Lower is better."""

from __future__ import annotations

from collections.abc import Sequence

import numpy as np

from flydrone.sim.toy import EpisodeResult

COLLISION_COST = 100.0
FALSE_ALARM_COST = 10.0
ENERGY_WEIGHT = 0.05


def episode_cost(r: EpisodeResult) -> float:
    return (
        COLLISION_COST * r.collided
        + FALSE_ALARM_COST * r.false_alarm
        + ENERGY_WEIGHT * r.energy
    )


def summarize(results: Sequence[EpisodeResult]) -> dict[str, float]:
    threats = [r for r in results if r.threat]
    safe = [r for r in results if not r.threat]
    return {
        "cost": float(np.mean([episode_cost(r) for r in results])),
        "collision_rate": float(np.mean([r.collided for r in threats])) if threats else 0.0,
        "false_alarm_rate": float(np.mean([r.escaped for r in safe])) if safe else 0.0,
        "crash_rate": float(np.mean([r.crashed for r in results])),
        "mean_energy": float(np.mean([r.energy for r in results])),
        "n_episodes": float(len(results)),
    }
