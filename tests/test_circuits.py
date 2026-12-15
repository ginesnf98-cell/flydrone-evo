from dataclasses import asdict

import numpy as np
import pytest

from flydrone.circuits.heading import pfl3_yaw_rate, wrap_angle
from flydrone.circuits.looming import (
    BOUNDS,
    PARAM_NAMES,
    LoomingEscapeCircuit,
    LoomingParams,
    from_unit_vector,
    to_unit_vector,
)
from flydrone.sensing import LoomingSensor, angular_size

DT = 0.01


def test_angular_size_known_values():
    assert angular_size(1.0, 1.0) == pytest.approx(np.pi)
    assert angular_size(2.0, 1.0) == pytest.approx(np.pi / 3)  # 2*asin(1/2)
    assert angular_size(10.0, 0.2) < angular_size(5.0, 0.2)


def test_sensor_detects_drift_only_for_passing_object():
    s = LoomingSensor()
    drone = np.zeros(3)
    # Head-on approach: bearing constant -> no drift.
    for d in [5.0, 4.9, 4.8]:
        _, dtheta, omega, _ = s.step(drone, np.array([d, 0, 0]), 0.2, DT)
    assert dtheta > 0 and omega == pytest.approx(0.0, abs=1e-6)
    # Passing object: bearing changes -> positive drift.
    s.reset()
    for y in [1.0, 1.05, 1.10]:
        _, _, omega, _ = s.step(drone, np.array([2.0, y, 0]), 0.2, DT)
    assert omega > 0.5


def test_unit_vector_roundtrip_and_bounds():
    p = LoomingParams()
    x = to_unit_vector(p)
    assert np.all((x >= 0) & (x <= 1))
    assert from_unit_vector(x) == pytest.approx(p)
    extreme = from_unit_vector(np.full(len(PARAM_NAMES), 5.0))  # clipped
    assert extreme.w_size == BOUNDS["w_size"][1]


def test_circuit_ignores_small_static_object():
    c = LoomingEscapeCircuit()
    for _ in range(200):
        out = c.step(theta=0.01, dtheta=0.0, omega=0.0, dt=DT)
    assert not c.fired and not out["escaping"]


def test_circuit_fires_on_fast_looming():
    c = LoomingEscapeCircuit()
    theta = 0.02
    for _ in range(100):
        theta *= 1.05  # expanding fast
        c.step(theta=theta, dtheta=theta * 5.0, omega=0.0, dt=DT)
    assert c.fired


def test_opponency_suppresses_lplc2():
    c = LoomingEscapeCircuit(LoomingParams(opponency=10.0))
    centred = c.step(theta=0.2, dtheta=1.0, omega=0.0, dt=DT)["lplc2"]
    c.reset()
    drifting = c.step(theta=0.2, dtheta=1.0, omega=2.0, dt=DT)["lplc2"]
    assert drifting < centred


@pytest.mark.parametrize("goal", [0.5, -0.5, 2.0, -2.0])
def test_pfl3_turns_towards_goal(goal):
    rate = pfl3_yaw_rate(heading=0.0, goal=goal)
    assert np.sign(rate) == np.sign(wrap_angle(goal - 0.0))


def test_pfl3_goal_is_fixed_point():
    assert pfl3_yaw_rate(1.0, 1.0) == pytest.approx(0.0, abs=1e-9)


def test_registry_round_trip_for_both_models():
    from flydrone.circuits import TTCParams, decode, encode, load_params, make_circuit, model_of

    for p in (LoomingParams(), TTCParams()):
        model = model_of(p)
        assert asdict(decode(model, encode(p))) == pytest.approx(asdict(p))
        assert load_params(asdict(p)) == p
        assert make_circuit(p).p is p


def test_ttc_baseline_fires_on_collision_course_and_ignores_drift():
    from flydrone.circuits import TTCBaselineCircuit, TTCParams

    p = TTCParams(tau_threshold=0.5, bearing_rate_max=0.3, theta_min=0.02, tau_filter=0.02)
    dt, radius, speed = 0.01, 0.2, 6.0
    head_on = TTCBaselineCircuit(p)
    drifting = TTCBaselineCircuit(p)
    prev = None
    fired = {"head_on": False, "drifting": False}
    for k in range(150):
        dist = 8.0 - speed * k * dt
        theta = 2 * np.arcsin(min(radius / dist, 1.0))
        dtheta = 0.0 if prev is None else (theta - prev) / dt
        prev = theta
        fired["head_on"] |= bool(head_on.step(theta, dtheta, 0.0, dt)["fired_now"])
        fired["drifting"] |= bool(drifting.step(theta, dtheta, 1.0, dt)["fired_now"])
    assert fired["head_on"] and not fired["drifting"]
