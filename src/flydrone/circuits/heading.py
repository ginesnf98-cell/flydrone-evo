"""Goal-directed steering inspired by the fly central complex (EPG -> PFL3).

EPG neurons carry a heading estimate (an activity bump in the ellipsoid body).
PFL3 neurons combine heading with a stored goal direction; left and right PFL3
populations have offset preferred headings, and their difference drives turning
(Mussells Pires et al. 2024, Nature 626:808; Westeinde et al. 2024, Nature 626:819).

On the drone, the IMU yaw estimate plays the role of the EPG heading signal.

Model: R = f(a*cos(h - g - d) + b), L = f(a*cos(h - g + d) + b), yaw_rate = k * (L - R)
with f a rectifier. The goal is a stable fixed point and the anti-goal is unstable.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class HeadingParams:
    gain: float = 2.0  # rad/s per unit PFL3 imbalance
    offset: float = np.pi / 4  # rad, preferred-heading offset of each population
    amplitude: float = 1.0
    baseline: float = 0.5


def wrap_angle(a: float) -> float:
    return float((a + np.pi) % (2 * np.pi) - np.pi)


def pfl3_yaw_rate(heading: float, goal: float, p: HeadingParams | None = None) -> float:
    """Yaw-rate command (rad/s, positive = counter-clockwise) towards ``goal``."""
    p = p if p is not None else HeadingParams()
    err = heading - goal
    right = max(0.0, p.amplitude * np.cos(err - p.offset) + p.baseline)
    left = max(0.0, p.amplitude * np.cos(err + p.offset) + p.baseline)
    return float(p.gain * (left - right))
