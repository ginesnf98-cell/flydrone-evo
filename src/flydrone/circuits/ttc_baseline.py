"""Engineering baseline: time-to-contact threshold with a bearing-rate gate.

This is how an engineer would write the same reflex without any biology:

* **Time to contact** ``tau = theta / (dtheta/dt)`` (Lee 1976): for an object approaching at
  constant speed it is the time left before impact, whatever its size or speed.
* **Constant bearing, decreasing range** (the sailors' and pilots' collision rule): an
  object on a collision course does not drift across the field of view, so objects whose
  bearing changes faster than a limit are ignored.
* A first-order low-pass filter on the measured rates, because differentiating a noisy
  angle amplifies the noise.

Same interface as :class:`flydrone.circuits.looming.LoomingEscapeCircuit` (``.p.escape_*``,
``step()`` returning ``fired_now`` / ``escaping``), so the simulators and the evolution code
use it unchanged. It is evolved with the same budget as the fly-inspired circuit, to check
whether the fly's structure buys anything over the textbook rule.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class TTCParams:
    """Defaults are a hand-tuned starting point; evolution improves on them."""

    tau_threshold: float = 0.5  # s, fire when the filtered time to contact drops below this
    bearing_rate_max: float = 0.5  # rad/s, ignore objects drifting faster than this
    theta_min: float = 0.05  # rad, ignore objects that still look tiny
    tau_filter: float = 0.03  # s, low-pass time constant on the measured rates
    escape_accel: float = 6.0  # m/s^2, strength of escape manoeuvre (same as fly circuit)
    escape_time: float = 0.4  # s, duration of escape manoeuvre (same as fly circuit)


BOUNDS: dict[str, tuple[float, float]] = {
    "tau_threshold": (0.05, 2.0),
    "bearing_rate_max": (0.01, 3.0),
    "theta_min": (0.0, 0.5),
    "tau_filter": (0.005, 0.2),
    "escape_accel": (1.0, 10.0),
    "escape_time": (0.1, 1.0),
}


class TTCBaselineCircuit:
    """Stateful time-to-contact detector. Call :meth:`step` once per control tick."""

    def __init__(self, params: TTCParams | None = None):
        self.p = params if params is not None else TTCParams()
        self.reset()

    def reset(self) -> None:
        self.dtheta_f = 0.0
        self.omega_f = 0.0
        self.escape_left = 0.0
        self.fired = False

    def step(
        self, theta: float, dtheta: float, omega: float, dt: float
    ) -> dict[str, float | bool]:
        p = self.p
        k = dt / max(p.tau_filter, dt)
        self.dtheta_f += k * (dtheta - self.dtheta_f)
        self.omega_f += k * (omega - self.omega_f)
        tau = theta / self.dtheta_f if self.dtheta_f > 1e-9 else np.inf

        fired_now = False
        if (not self.fired and theta >= p.theta_min and tau <= p.tau_threshold
                and self.omega_f <= p.bearing_rate_max):
            self.fired = True
            fired_now = True
            self.escape_left = p.escape_time
        escaping = self.escape_left > 0.0
        if escaping:
            self.escape_left -= dt
        return {"tau": float(tau), "omega_f": self.omega_f, "fired_now": fired_now,
                "escaping": escaping}
