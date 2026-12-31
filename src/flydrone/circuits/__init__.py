"""Escape controllers and a small registry so simulators and optimisers handle any of them.

Models:
    "fly"  LPLC2 + LC4 -> Giant Fiber circuit (flydrone.circuits.looming), 10 parameters
    "fly_filtered"  the same circuit with smoothed inputs and drift-inhibited LC4, 12
    "ttc"  engineering baseline: time to contact + bearing-rate gate (ttc_baseline), 6
"""

from __future__ import annotations

from dataclasses import asdict, fields
from typing import Any

import numpy as np

from flydrone.circuits import looming, ttc_baseline
from flydrone.circuits.heading import HeadingParams, pfl3_yaw_rate
from flydrone.circuits.looming import (
    FilteredLoomingCircuit,
    FilteredLoomingParams,
    LoomingEscapeCircuit,
    LoomingParams,
    from_unit_vector,
    to_unit_vector,
)
from flydrone.circuits.ttc_baseline import TTCBaselineCircuit, TTCParams

MODELS: dict[str, tuple[type, dict[str, tuple[float, float]], type]] = {
    "fly": (LoomingParams, looming.BOUNDS, LoomingEscapeCircuit),
    "fly_filtered": (FilteredLoomingParams, looming.FILTERED_BOUNDS, FilteredLoomingCircuit),
    "ttc": (TTCParams, ttc_baseline.BOUNDS, TTCBaselineCircuit),
}


def model_of(params: Any) -> str:
    for name, (cls, _, _) in MODELS.items():
        if type(params) is cls:
            return name
    raise TypeError(f"unknown parameter type {type(params).__name__}")


def param_names(model: str) -> list[str]:
    return [f.name for f in fields(MODELS[model][0])]


def encode(params: Any) -> np.ndarray:
    """Parameters -> unit hypercube [0, 1]^n (what the optimiser sees)."""
    bounds = MODELS[model_of(params)][1]
    d = asdict(params)
    return np.array([(d[k] - bounds[k][0]) / (bounds[k][1] - bounds[k][0]) for k in d])


def decode(model: str, x: np.ndarray) -> Any:
    """Unit hypercube -> parameters of ``model``; values are clipped to the bounds."""
    cls, bounds, _ = MODELS[model]
    x = np.clip(np.asarray(x, dtype=float), 0.0, 1.0)
    names = param_names(model)
    return cls(**{k: bounds[k][0] + float(v) * (bounds[k][1] - bounds[k][0])
                  for k, v in zip(names, x, strict=True)})


def make_circuit(params: Any):
    """Build the stateful controller for a parameter object (None -> no reflex)."""
    if params is None:
        return None
    return MODELS[model_of(params)][2](params)


def load_params(d: dict[str, float]) -> Any:
    """Parameters from a JSON dict; the model is recognised from the keys."""
    for cls, _, _ in MODELS.values():
        if set(d) == {f.name for f in fields(cls)}:
            return cls(**d)
    raise ValueError(f"parameter keys match no model: {sorted(d)}")


__all__ = [
    "MODELS",
    "FilteredLoomingCircuit",
    "FilteredLoomingParams",
    "HeadingParams",
    "LoomingEscapeCircuit",
    "LoomingParams",
    "TTCBaselineCircuit",
    "TTCParams",
    "decode",
    "encode",
    "from_unit_vector",
    "load_params",
    "make_circuit",
    "model_of",
    "param_names",
    "pfl3_yaw_rate",
    "to_unit_vector",
]
