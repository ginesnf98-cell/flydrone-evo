"""Looming-escape circuit inspired by the Drosophila giant fiber pathway.

Biology (simplified):
    LPLC2 (encodes angular size)  --\\
                                     +--> Giant Fiber (GF) --> escape takeoff
    LC4   (encodes angular speed) --/

Ache et al. (2019) showed that the GF sums an LPLC2 "size" input and an LC4
"speed" input, and that a model summing both optical variables reproduces GF
responses. LPLC2 is selective for expansion centred in its receptive field and
rejects other motion (radial motion opponency, Klapoetke et al. 2017); we model
that as sideways drift of the object inhibiting LPLC2. Here the GF is a leaky
integrator with a firing threshold; when it fires, the drone executes a short
escape manoeuvre.

What is biological and what is not:
    * The topology (two looming channels converging on one command neuron) is
      taken from the fly.
    * The nonlinearities, time constants and weights are free parameters tuned
      by evolution, not measured values. Connectome synapse counts can be used
      as a prior for the relative weights (see scripts/fetch_connectome.py).
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, fields

import numpy as np


@dataclass
class LoomingParams:
    """Defaults are a hand-tuned baseline (no opponency); evolution improves on them."""

    w_size: float = 1.0  # LPLC2 -> GF weight
    w_speed: float = 1.0  # LC4 -> GF weight
    size_mid: float = 0.10  # rad, angular size giving half LPLC2 activation
    size_slope: float = 12.0  # 1/rad, steepness of LPLC2 sigmoid
    opponency: float = 0.0  # s/rad, how much sideways drift suppresses LPLC2
    speed_scale: float = 1.0  # rad/s, expansion speed normaliser for LC4
    tau_gf: float = 0.03  # s, GF membrane time constant
    threshold: float = 0.8  # GF firing threshold
    escape_accel: float = 6.0  # m/s^2, strength of escape manoeuvre
    escape_time: float = 0.4  # s, duration of escape manoeuvre


# Search bounds for evolution (low, high), same order as the dataclass fields.
BOUNDS: dict[str, tuple[float, float]] = {
    "w_size": (0.0, 3.0),
    "w_speed": (0.0, 3.0),
    "size_mid": (0.02, 0.8),
    "size_slope": (1.0, 60.0),
    "opponency": (0.0, 20.0),
    "speed_scale": (0.05, 5.0),
    "tau_gf": (0.005, 0.2),
    "threshold": (0.1, 3.0),
    "escape_accel": (1.0, 10.0),
    "escape_time": (0.1, 1.0),
}

PARAM_NAMES = [f.name for f in fields(LoomingParams)]


def to_unit_vector(p: LoomingParams) -> np.ndarray:
    """Map parameters to the unit hypercube [0, 1]^n (what the optimiser sees)."""
    d = asdict(p)
    return np.array(
        [(d[k] - BOUNDS[k][0]) / (BOUNDS[k][1] - BOUNDS[k][0]) for k in PARAM_NAMES]
    )


def from_unit_vector(x: np.ndarray) -> LoomingParams:
    """Inverse of :func:`to_unit_vector`; values are clipped to the bounds."""
    x = np.clip(np.asarray(x, dtype=float), 0.0, 1.0)
    values = {
        k: BOUNDS[k][0] + float(xi) * (BOUNDS[k][1] - BOUNDS[k][0])
        for k, xi in zip(PARAM_NAMES, x, strict=True)
    }
    return LoomingParams(**values)


def _sigmoid(z: float) -> float:
    return float(1.0 / (1.0 + np.exp(-np.clip(z, -60.0, 60.0))))


class LoomingEscapeCircuit:
    """Stateful LPLC2 + LC4 -> GF circuit. Call :meth:`step` once per control tick."""

    def __init__(self, params: LoomingParams | None = None):
        self.p = params if params is not None else LoomingParams()
        self.reset()

    def reset(self) -> None:
        self.v_gf = 0.0
        self.escape_left = 0.0
        self.fired = False

    def _lc4(self, dtheta: float, omega: float) -> float:
        return float(np.tanh(max(dtheta, 0.0) / self.p.speed_scale))  # expansion only

    def step(
        self, theta: float, dtheta: float, omega: float, dt: float
    ) -> dict[str, float | bool]:
        """One tick. ``omega`` is the object's drift across the visual field (rad/s)."""
        p = self.p
        # Radial motion opponency: sideways drift of the object inhibits LPLC2.
        lplc2 = _sigmoid(p.size_slope * (theta - p.size_mid) - p.opponency * omega)
        lc4 = self._lc4(dtheta, omega)
        drive = p.w_size * lplc2 + p.w_speed * lc4
        self.v_gf += dt / p.tau_gf * (drive - self.v_gf)

        fired_now = False
        if not self.fired and self.v_gf >= p.threshold:
            self.fired = True
            fired_now = True
            self.escape_left = p.escape_time
        escaping = self.escape_left > 0.0
        if escaping:
            self.escape_left -= dt
        return {
            "lplc2": lplc2,
            "lc4": lc4,
            "v_gf": self.v_gf,
            "fired_now": fired_now,
            "escaping": escaping,
        }


@dataclass
class FilteredLoomingParams(LoomingParams):
    """The fly circuit plus two changes, to find out what the plain one lacks.

    Both are modelling choices, not measurements: neurons do integrate over time and are
    inhibited divisively, but nobody measured these numbers in LPLC2 or LC4.
    """

    tau_in: float = 0.03  # s, low-pass on expansion and drift before LPLC2 and LC4
    lc4_opponency: float = 0.0  # s/rad, divisive inhibition of LC4 by sideways drift


FILTERED_BOUNDS = {**BOUNDS, "tau_in": (0.005, 0.3), "lc4_opponency": (0.0, 20.0)}


class FilteredLoomingCircuit(LoomingEscapeCircuit):
    """Same circuit fed with smoothed signals; LC4 can also be inhibited by drift."""

    p: FilteredLoomingParams

    def __init__(self, params: FilteredLoomingParams | None = None):
        super().__init__(params if params is not None else FilteredLoomingParams())

    def reset(self) -> None:
        super().reset()
        self.dtheta_f = self.omega_f = 0.0

    def step(self, theta: float, dtheta: float, omega: float, dt: float):
        k = dt / max(self.p.tau_in, dt)
        self.dtheta_f += k * (dtheta - self.dtheta_f)
        self.omega_f += k * (omega - self.omega_f)
        return super().step(theta, self.dtheta_f, self.omega_f, dt)

    def _lc4(self, dtheta: float, omega: float) -> float:
        return super()._lc4(dtheta, omega) / (1.0 + self.p.lc4_opponency * omega)
