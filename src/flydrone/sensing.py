"""Simulated visual features of an approaching object.

Instead of rendering camera images (slow on CPU), we compute the two optical
variables that the fly's looming detectors are thought to encode directly from
geometry:

* angular size ``theta`` of the object (encoded by LPLC2 neurons), and
* its rate of expansion ``dtheta/dt`` (encoded by LC4 neurons), and
* how fast the object drifts across the visual field ``omega`` (rad/s).

An object on a collision course expands without drifting (constant bearing);
one that will pass by also drifts sideways. LPLC2 neurons reject such
non-centred motion through radial motion opponency (Klapoetke et al. 2017,
Nature 551:237). See Ache et al. (2019) Curr. Biol. 29:1073 for the size/speed
split between LPLC2 and LC4.
"""

from __future__ import annotations

import numpy as np


def angular_size(distance: float, radius: float) -> float:
    """Full angular size (rad) of a sphere of ``radius`` seen from ``distance``.

    Distance is measured between centres. Inside the sphere the angle saturates
    at pi.
    """
    if distance <= radius:
        return float(np.pi)
    return float(2.0 * np.arcsin(radius / distance))


class LoomingSensor:
    """Turns object/drone positions into (theta, dtheta, bearing) each step."""

    def __init__(self, noise_std: float = 0.0, rng: np.random.Generator | None = None,
                 bearing_noise: float = 0.0):
        self.noise_std = noise_std
        self.bearing_noise = bearing_noise  # rad, per axis; 0 = drift is measured perfectly
        self.rng = rng if rng is not None else np.random.default_rng()
        self._prev_theta: float | None = None
        self._prev_bearing: np.ndarray | None = None

    def reset(self) -> None:
        self._prev_theta = None
        self._prev_bearing = None

    def step(
        self,
        drone_pos: np.ndarray,
        obj_pos: np.ndarray,
        obj_radius: float,
        dt: float,
    ) -> tuple[float, float, float, np.ndarray]:
        """Return ``(theta, dtheta, omega, bearing)`` for this time step."""
        rel = np.asarray(obj_pos, dtype=float) - np.asarray(drone_pos, dtype=float)
        dist = float(np.linalg.norm(rel))
        theta = angular_size(dist, obj_radius)
        if self.noise_std > 0:
            theta = max(0.0, theta + float(self.rng.normal(0.0, self.noise_std)))
        bearing = rel / dist if dist > 1e-9 else np.zeros(3)
        if self.bearing_noise > 0:
            bearing = bearing + self.rng.normal(0.0, self.bearing_noise, 3)
            bearing /= np.linalg.norm(bearing)

        dtheta = 0.0 if self._prev_theta is None else (theta - self._prev_theta) / dt
        if self._prev_bearing is None:
            omega = 0.0
        else:
            cos_a = float(np.clip(bearing @ self._prev_bearing, -1.0, 1.0))
            omega = float(np.arccos(cos_a)) / dt
        self._prev_theta = theta
        self._prev_bearing = bearing
        return theta, dtheta, omega, bearing
