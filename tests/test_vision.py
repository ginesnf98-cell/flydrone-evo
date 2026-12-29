import numpy as np

from flydrone.sensing import LoomingSensor
from flydrone.sim.toy import HOME, make_scenario, run_episode
from flydrone.vision import CompoundEye, fibonacci_sphere

DT = 0.01


def watch(threat, seed, ttc, rot=None):
    """Look at a throw from a fixed point until ``ttc`` seconds before closest approach."""
    rng = np.random.default_rng(seed)
    sc = make_scenario(rng, threat)
    eye, exact = CompoundEye(rng), LoomingSensor()
    t_hit = np.linalg.norm(sc.obj_start - HOME) / np.linalg.norm(sc.obj_vel)
    obj = sc.obj_start.copy()
    for _ in range(int((t_hit - ttc) / DT)):
        seen = eye.step(HOME, obj, sc.obj_radius, DT, rot=rot)
        true = exact.step(HOME, obj, sc.obj_radius, DT)
        obj = obj + sc.obj_vel * DT
    return seen, true


def test_directions_are_unit_and_balanced():
    d = fibonacci_sphere(1500)
    assert np.allclose(np.linalg.norm(d, axis=1), 1.0)
    assert np.linalg.norm(d.mean(axis=0)) < 1e-2


def test_eye_recovers_size_and_bearing_from_pixels():
    for seed in range(8):
        seen, true = watch(True, seed, ttc=0.15)
        assert abs(seen[0] - true[0]) < 0.35 * true[0]
        assert np.degrees(np.arccos(seen[3] @ true[3])) < 5


def test_drift_separates_near_misses_from_threats():
    threats = [watch(True, s, ttc=0.25)[0][2] for s in range(8)]
    misses = [watch(False, s, ttc=0.25)[0][2] for s in range(8)]
    assert np.median(misses) > 3 * np.median(threats)


def test_bearing_is_in_the_world_frame_when_the_body_is_tilted():
    a = 0.4
    rot = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
    seen, true = watch(True, 3, ttc=0.15, rot=rot)
    assert np.degrees(np.arccos(seen[3] @ true[3])) < 5


def test_blank_scene_reports_nothing():
    eye = CompoundEye(np.random.default_rng(0))
    for _ in range(50):
        theta, _, omega, _ = eye.step(HOME, HOME + [500.0, 0, 0], 0.1, DT)
    assert theta < 0.02 and omega < 0.5


def test_toy_episode_runs_from_pixels():
    from flydrone.circuits.looming import LoomingParams

    params = LoomingParams(size_mid=0.08, threshold=0.6, escape_accel=10.0)
    rng = np.random.default_rng(0)
    results = [run_episode(params, make_scenario(rng, True), rng=rng, eye=True)
               for _ in range(10)]
    assert sum(r.escaped for r in results) >= 8


def test_more_pixels_see_the_object_earlier():
    def first_seen(n):
        eye, first = CompoundEye(np.random.default_rng(0), n_ommatidia=n), 0
        for k in range(100):  # 0.15 m ball, 10 m away, 8 m/s
            theta, *_ = eye.step(HOME, HOME + [10.0 - 8 * k * DT, 0, 0], 0.15, DT)
            if theta > 0.02:
                return k
            first = k
        return first

    assert first_seen(6000) < first_seen(1500)


def test_bearing_noise_makes_a_steady_object_seem_to_drift():
    rng = np.random.default_rng(0)
    for noise in (0.0, 0.002):
        sensor = LoomingSensor(rng=rng, bearing_noise=noise)
        drift = [sensor.step(HOME, HOME + [3.0, 0, 0], 0.1, DT)[2] for _ in range(50)]
        assert (np.mean(drift) > 0.1) == (noise > 0)
