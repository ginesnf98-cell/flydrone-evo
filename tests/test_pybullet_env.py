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
REFLEX = LoomingParams(size_mid=0.08, threshold=0.6, escape_accel=3.8, escape_time=0.55,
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


def test_fast_drone_flies_like_the_library():
    """Same motor commands and same path as CtrlAviary + DSLPIDControl during a dodge."""
    from gym_pybullet_drones.control.DSLPIDControl import DSLPIDControl
    from gym_pybullet_drones.envs.CtrlAviary import CtrlAviary
    from gym_pybullet_drones.utils.enums import DroneModel, Physics

    from flydrone.sim.fast_crazyflie import FastCrazyflie

    def make():
        return CtrlAviary(drone_model=DroneModel.CF2X, num_drones=1,
                          initial_xyzs=np.array([[0.0, 0.0, 1.0]]), physics=Physics.PYB,
                          pyb_freq=240, ctrl_freq=120, gui=False, user_debug_gui=False)

    env, env_fast, pid = make(), make(), DSLPIDControl(drone_model=DroneModel.CF2X)
    fast = FastCrazyflie(env_fast)
    obs, _ = env.reset()
    for k in range(180):
        target = np.array([0.0, 0.0, 1.0]) if k < 40 else np.array([0.5, -0.3, 1.2])
        vel = np.array([1.0, 0.0, 0.3]) if 40 <= k < 80 else np.zeros(3)
        rpm, _, _ = pid.computeControlFromState(control_timestep=fast.dt, state=obs[0],
                                                target_pos=target, target_vel=vel)
        obs, *_ = env.step(rpm.reshape(1, 4))
        fast.step(target, vel)
    assert np.allclose(obs[0][0:3], fast.pos, atol=1e-9)
    assert np.allclose(obs[0][10:13], fast.vel, atol=1e-9)
    env.close()
    env_fast.close()


def test_pixel_eye_dodges_on_the_crazyflie():
    from flydrone.sim.pybullet_env import run_episode as run

    rng = np.random.default_rng(5)
    results = [run(REFLEX, make_scenario(rng, True), rng=rng, eye=True) for _ in range(8)]
    assert sum(r.escaped for r in results) >= 7
    assert sum(r.collided for r in results) <= 4


def test_a_crash_after_the_ball_has_passed_still_counts(env):
    violent = LoomingParams(threshold=1e-9, escape_accel=5.0, escape_time=1.0)
    throws = [make_scenario(np.random.default_rng(s), True) for s in range(6)]
    without = [env.run_episode(violent, sc, settle=0.0) for sc in throws]
    with_settle = [env.run_episode(violent, sc) for sc in throws]
    assert sum(r.crashed for r in with_settle) > sum(r.crashed for r in without)


def test_mission_compass_holds_course_and_reflex_keeps_it_alive(env):
    from flydrone.circuits import TTCParams
    from flydrone.sim.mission import fly_mission

    reflex = TTCParams(tau_threshold=0.8, bearing_rate_max=0.45, theta_min=0.02, tau_filter=0.15,
                       escape_accel=3.8, escape_time=0.55)
    alone = [fly_mission(env, None, 1.0, s, 12.0) for s in range(6)]
    dodging = [fly_mission(env, reflex, 1.0, s, 12.0, record=True) for s in range(6)]
    assert sum(r.survived for r in dodging) > sum(r.survived for r in alone)
    assert all(len(r.path) == len(r.fired) == len(r.ball_path) for r in dodging)
    calm = fly_mission(env, None, 1.0, 0, 1.9)  # no ball is thrown before 2 s
    assert calm.survived and calm.throws == 0
