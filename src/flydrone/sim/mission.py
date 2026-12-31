"""A whole mission on the Crazyflie: hold a course while balls are thrown at the drone.

Two fly-inspired circuits share the drone:

* **Compass** (``circuits/heading.py``, EPG -> PFL3): turns the direction of travel towards a
  goal direction. An escape throws the drone off course; this circuit brings it back.
* **Reflex** (any detector of ``flydrone.circuits``): interrupts it with a sideways jump.

The detectors were evolved for a hovering drone. They can be used in flight because an object
on a collision course keeps a constant bearing whether or not the observer moves.

Simplifications: "heading" is the direction of travel, the body itself does not yaw; balls fly
straight, one at a time; vision is geometry plus noise, as in the "pybullet-noisy" simulator.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from flydrone.circuits import make_circuit
from flydrone.circuits.heading import pfl3_yaw_rate, wrap_angle
from flydrone.evolution import SENSOR_NOISE
from flydrone.sensing import LoomingSensor
from flydrone.sim.pybullet_env import GROUND_Z, PyBulletThrowEnv, _segment_min_distance
from flydrone.sim.toy import DRONE_RADIUS, HOME

CRUISE = 0.8  # m/s
FIRST_THROW = 2.0  # s
PAUSE = 4.0  # s between a ball going away and the next throw


@dataclass
class MissionResult:
    survived: bool
    crashed: bool
    time: float  # s flown
    throws: int
    escapes: int
    progress: float  # m travelled in the goal direction
    course_error: float  # rad, |direction of travel - goal| at the end
    path: list[np.ndarray] = field(default_factory=list)
    ball_path: list[np.ndarray | None] = field(default_factory=list)
    fired: list[bool] = field(default_factory=list)


def _throw(rng: np.random.Generator, pos: np.ndarray, vel: np.ndarray, aimed: bool):
    """Ball aimed at where the drone will be if it keeps going (or 1-2 m beside it)."""
    distance, speed = rng.uniform(6.0, 10.0), rng.uniform(4.0, 9.0)
    radius, az, el = rng.uniform(0.10, 0.30), rng.uniform(-np.pi, np.pi), rng.uniform(-0.1, 0.3)
    start = pos + distance * np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
    aim = pos + vel * distance / speed
    line = (aim - start) / np.linalg.norm(aim - start)
    if not aimed:
        side = np.cross(line, [0.0, 0.0, 1.0])
        miss = rng.uniform(1.0, 2.0) + radius + DRONE_RADIUS
        aim = aim + rng.choice([-1.0, 1.0]) * miss * side / np.linalg.norm(side)
        line = (aim - start) / np.linalg.norm(aim - start)
    return start, speed * line, radius, distance / speed + 0.8


def fly_mission(env: PyBulletThrowEnv, params, goal: float, seed: int, duration: float = 30.0,
                record: bool = False) -> MissionResult:
    """Fly towards ``goal`` (rad) for ``duration`` s. ``params=None`` flies without reflex."""
    throws_rng, noise_rng = np.random.default_rng(seed), np.random.default_rng(seed + 1_000_003)
    drone, dt = env.drone, env.dt
    drone.reset()
    drone.extra_force = [0.0, 0.0, 0.0]
    target, heading = HOME.copy(), throws_rng.uniform(-np.pi, np.pi)
    for _ in range(int(0.5 / dt)):
        drone.step(target, np.zeros(3))

    circuit = make_circuit(params)
    ball = sensor = None
    next_throw, escape_left, speed = FIRST_THROW, 0.0, 0.0
    escape_dir = np.zeros(3)
    out = MissionResult(True, False, 0.0, 0, 0, 0.0, 0.0)
    start = drone.pos

    for k in range(int(duration / dt)):
        t, pos = k * dt, drone.pos
        if ball is None and t >= next_throw:
            aimed = bool(throws_rng.random() < 0.7)
            obj, obj_vel, radius, lasts = _throw(throws_rng, pos, drone.vel, aimed)
            ball, ball_end = True, t + lasts
            out.throws += 1
            sensor = LoomingSensor(SENSOR_NOISE, noise_rng, bearing_noise=SENSOR_NOISE)
            if circuit is not None:
                circuit.reset()

        if ball and circuit is not None:
            theta, dtheta, omega, bearing = sensor.step(pos, obj, radius, dt)
            if circuit.step(theta, dtheta, omega, dt)["fired_now"]:
                side = np.cross(bearing, [0.0, 0.0, 1.0])
                side /= np.linalg.norm(side)
                # The ball is aimed at where the drone is going, so jump the other way.
                if side @ drone.vel > 0:
                    side = -side
                escape_dir = side + np.array([0.0, 0.0, 0.5])
                escape_dir /= np.linalg.norm(escape_dir)
                escape_left, speed = circuit.p.escape_time, 0.0
                target = pos.copy()
                out.escapes += 1
                if record:
                    out.fired.append(True)
        if record and len(out.fired) <= k:
            out.fired.append(False)

        if escape_left > 0:
            speed += circuit.p.escape_accel * dt
            vel = escape_dir * speed
            escape_left -= dt
            if escape_left <= 0:  # the jump leaves the drone travelling sideways
                heading = float(np.arctan2(escape_dir[1], escape_dir[0]))
        else:
            if not (ball and circuit is not None and circuit.fired):
                # After a jump, keep going until the ball is gone, then turn back.
                heading = wrap_angle(heading + pfl3_yaw_rate(heading, goal) * dt)
            climb = np.clip(HOME[2] - target[2], -0.3, 0.3)  # back to the cruise height
            vel = np.array([CRUISE * np.cos(heading), CRUISE * np.sin(heading), climb])
        target = target + vel * dt
        drone.step(target, vel)

        new = drone.pos
        if ball:
            new_obj = obj + obj_vel * dt
            if _segment_min_distance(obj - pos, new_obj - new) <= radius + DRONE_RADIUS:
                out.survived = False
            obj = new_obj
            if t >= ball_end:
                ball, next_throw = None, t + PAUSE
        if new[2] < GROUND_Z:
            out.survived, out.crashed = False, True
        if record:
            out.path.append(new)
            out.ball_path.append(obj.copy() if ball else None)
        out.time = t + dt
        if not out.survived:
            break

    out.progress = float((drone.pos - start) @ [np.cos(goal), np.sin(goal), 0.0])
    out.course_error = abs(wrap_angle(heading - goal))
    return out
