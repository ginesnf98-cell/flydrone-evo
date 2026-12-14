"""Tests for the PyBullet Crazyflie simulator. Skipped when gym-pybullet-drones is missing
(as in CI, which only runs the fast toy-simulator tests)."""

import numpy as np
import pytest

pytest.importorskip("pybullet")
pytest.importorskip("gym_pybullet_drones")

from flydrone.circuits.looming import LoomingParams  # noqa: E402
from flydrone.fitness import episode_cost  # noqa: E402
from flydrone.sim.pybullet_env import PyBulletThrowEnv  # noqa: E402
from flydrone.sim.toy import HOME, EpisodeResult, make_scenario  # noqa: E402

# Escapes moderately: strong enough to dodge, gentle enough not to crash.
REFLEX = LoomingParams(size_mid=0.08, threshold=0.6, escape_accel=6.0, escape_time=0.8,
                       opponency=3.0)


@pytest.fixture(scope="module")
def env():
    e = PyBulletThrowEnv()
    yield e
    e.close()


def test_pid_alone_holds_hover(env):
    s = make_scenario(np.random.default_rng(1), threat=False)
    r = env.run_episode(None, s, record=True)
    assert isinstance(r, EpisodeResult)
    assert not r.collided and not r.crashed
    assert max(np.linalg.norm(np.array(r.trajectory) - HOME, axis=1)) < 0.05


def test_pid_alone_gets_hit_by_threats(env):
    rng = np.random.default_rng(0)
    results = [env.run_episode(None, make_scenario(rng, threat=True)) for _ in range(4)]
    assert all(r.collided for r in results)


def test_reflex_dodges_threats(env):
    rng = np.random.default_rng(2)
    results = [env.run_episode(REFLEX, make_scenario(rng, threat=True)) for _ in range(6)]
    assert np.mean([r.collided for r in results]) <= 1 / 6
    assert all(r.escaped for r in results)


def test_episode_is_deterministic_and_cost_finite(env):
    s = make_scenario(np.random.default_rng(3), threat=True)
    a = env.run_episode(REFLEX, s)
    b = env.run_episode(REFLEX, s)
    assert a.collided == b.collided and a.energy == pytest.approx(b.energy)
    assert np.isfinite(episode_cost(a))
