import numpy as np

from flydrone.circuits.looming import LoomingParams
from flydrone.fitness import episode_cost, summarize
from flydrone.sim.toy import make_scenario, run_episode


def test_hover_only_gets_hit_by_threats():
    rng = np.random.default_rng(0)
    results = [run_episode(None, make_scenario(rng, threat=True)) for _ in range(20)]
    assert all(r.collided for r in results)


def test_near_misses_do_not_collide_without_reflex():
    rng = np.random.default_rng(1)
    results = [run_episode(None, make_scenario(rng, threat=False)) for _ in range(20)]
    assert not any(r.collided for r in results)


def test_reflex_avoids_most_threats():
    rng = np.random.default_rng(2)
    p = LoomingParams(size_mid=0.08, threshold=0.6, escape_accel=10.0, opponency=3.0)
    results = [run_episode(p, make_scenario(rng, threat=True)) for _ in range(50)]
    assert np.mean([r.collided for r in results]) < 0.2


def test_episode_is_deterministic():
    s = make_scenario(np.random.default_rng(3))
    a = run_episode(LoomingParams(), s)
    b = run_episode(LoomingParams(), s)
    assert a.collided == b.collided and a.energy == b.energy


def test_cost_and_summary_are_finite():
    rng = np.random.default_rng(4)
    results = [run_episode(LoomingParams(), make_scenario(rng)) for _ in range(30)]
    assert all(np.isfinite(episode_cost(r)) for r in results)
    m = summarize(results)
    assert 0.0 <= m["collision_rate"] <= 1.0 and 0.0 <= m["false_alarm_rate"] <= 1.0


def test_disturbances_keep_the_throws_and_are_bounded():
    from flydrone import evolution

    calm = evolution.make_scenarios(7, 20)
    evolution.set_disturbances(True)
    try:
        windy = evolution.make_scenarios(7, 20)
    finally:
        evolution.set_disturbances(False)
    for a, b in zip(calm, windy, strict=True):
        assert np.allclose(a.obj_start, b.obj_start) and a.threat == b.threat
        assert np.linalg.norm(a.wind_acc) == 0.0 and a.payload == 0.0
        assert 0.0 <= np.linalg.norm(b.wind_acc) <= 2.0 and -0.1 <= b.payload <= 0.3
