import numpy as np

from flydrone.circuits import FilteredLoomingParams, LoomingParams, TTCParams, make_circuit
from flydrone.replay import LEADS, Recording, firing_tick, score


def fake_recording(n=40, ticks=150, dt=1 / 120):
    """Objects that grow at random speeds; near misses also drift."""
    rng = np.random.default_rng(0)
    threat = rng.random(n) < 0.5
    left = 1.3 - np.arange(ticks)[:, None] * dt
    theta = rng.uniform(0.03, 0.1, n) / left + rng.normal(0, 0.002, (ticks, n))
    dtheta = np.diff(theta, axis=0, prepend=theta[:1]) / dt
    omega = np.abs(rng.normal(0, 0.1, (ticks, n))) + np.where(threat, 0, 0.8 / left)
    signals = np.stack([theta, dtheta, omega], axis=2).astype(np.float32)
    hit = np.tile(LEADS < 0.55, (n, 1))
    return Recording(signals, rng.integers(100, ticks, n), np.full(n, 1.3), threat, hit, dt)


def test_replay_fires_at_the_same_tick_as_the_circuits():
    rec = fake_recording()
    for params in (LoomingParams(size_mid=0.15, opponency=2.0, threshold=0.9),
                   LoomingParams(w_speed=0.0, size_mid=0.12, opponency=5.0, threshold=0.5),
                   FilteredLoomingParams(size_mid=0.15, opponency=2.0, threshold=0.9,
                                         tau_in=0.05, lc4_opponency=1.5),
                   TTCParams(tau_threshold=0.7, bearing_rate_max=0.6)):
        fast = firing_tick(params, rec)
        assert len(set(fast)) > 3
        for i in range(len(fast)):
            circuit, slow = make_circuit(params), -1
            for k in range(rec.length[i]):
                if circuit.step(*map(float, rec.signals[k, i]), rec.dt)["fired_now"]:
                    slow = k
                    break
            assert abs(slow - fast[i]) <= (slow >= 0)  # float32 may shift a tie by one tick


def test_score_extremes():
    rec = fake_recording()
    assert score(LoomingParams(threshold=1e9), rec) == (1.0, 0.0)  # never fires
    assert score(LoomingParams(threshold=1e-9), rec) == (0.0, 1.0)  # fires at once
