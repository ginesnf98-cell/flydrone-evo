"""Toy point-mass simulator: a hovering drone and an object thrown at it.

Deliberately simple and fast (pure NumPy, no physics engine) so that:
  * unit tests and CI run in seconds without PyBullet, and
  * evolution can be prototyped before moving to gym-pybullet-drones.

Simplifications (state these in the README):
  * The drone is a point mass with a first-order actuator lag and an
    acceleration limit; attitude dynamics are ignored.
  * The object flies in a straight line at constant speed (no gravity/drag).
  * Vision is replaced by exact geometry (see flydrone.sensing).
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from flydrone.circuits.looming import LoomingEscapeCircuit, LoomingParams
from flydrone.sensing import LoomingSensor

DRONE_RADIUS = 0.10  # m
HOME = np.array([0.0, 0.0, 1.0])


@dataclass
class Scenario:
    obj_start: np.ndarray
    obj_vel: np.ndarray
    obj_radius: float
    threat: bool  # True if the object is on a collision course
    duration: float


@dataclass
class EpisodeResult:
    collided: bool
    threat: bool
    escaped: bool  # GF fired at some point
    min_clearance: float  # m, min surface-to-surface distance
    energy: float  # integral of |a_cmd|^2 dt  (control effort)
    trajectory: list[np.ndarray] = field(default_factory=list)
    obj_trajectory: list[np.ndarray] = field(default_factory=list)
    crashed: bool = False  # hit the ground (PyBullet sim only); also counted in `collided`

    @property
    def false_alarm(self) -> bool:
        return self.escaped and not self.threat


def make_scenario(rng: np.random.Generator, threat: bool | None = None) -> Scenario:
    """Random throw. Threats aim at the drone; non-threats pass at a safe distance."""
    if threat is None:
        threat = bool(rng.random() < 0.7)
    distance = rng.uniform(6.0, 10.0)
    speed = rng.uniform(4.0, 9.0)
    radius = rng.uniform(0.10, 0.30)
    az = rng.uniform(-np.pi, np.pi)
    el = rng.uniform(-0.3, 0.3)
    direction = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
    start = HOME + distance * direction
    aim = HOME.copy()
    if not threat:
        # Offset the aim point perpendicular to the flight line so it misses.
        perp = np.cross(direction, [0.0, 0.0, 1.0])
        perp /= np.linalg.norm(perp)
        miss = rng.uniform(1.0, 2.0) + radius + DRONE_RADIUS
        aim = aim + rng.choice([-1.0, 1.0]) * miss * perp
    vel = speed * (aim - start) / np.linalg.norm(aim - start)
    duration = distance / speed + 0.8
    return Scenario(start, vel, radius, threat, duration)


def run_episode(
    params: LoomingParams | None,
    scenario: Scenario,
    dt: float = 0.01,
    kp: float = 8.0,
    kd: float = 4.0,
    tau_act: float = 0.05,
    a_max: float = 12.0,
    sensor_noise: float = 0.0,
    rng: np.random.Generator | None = None,
    record: bool = False,
) -> EpisodeResult:
    """Simulate one throw. ``params=None`` means hover controller only (no reflex)."""
    pos = HOME.copy()
    vel = np.zeros(3)
    acc = np.zeros(3)
    obj = scenario.obj_start.copy()

    sensor = LoomingSensor(noise_std=sensor_noise, rng=rng)
    circuit = LoomingEscapeCircuit(params) if params is not None else None
    escape_dir = np.zeros(3)

    collided = False
    escaped = False
    energy = 0.0
    min_clear = np.inf
    traj, obj_traj = [], []

    for _ in range(int(scenario.duration / dt)):
        # Baseline: PD position hold (stands in for the drone's normal autopilot).
        a_cmd = -kp * (pos - HOME) - kd * vel

        if circuit is not None:
            theta, dtheta, omega, bearing = sensor.step(pos, obj, scenario.obj_radius, dt)
            out = circuit.step(theta, dtheta, omega, dt)
            if out["fired_now"]:
                escaped = True
                # Jump sideways, away from the side the object is seen on, plus up.
                side = np.cross(bearing, [0.0, 0.0, 1.0])
                if np.linalg.norm(side) < 1e-6:
                    side = np.array([1.0, 0.0, 0.0])
                side /= np.linalg.norm(side)
                if np.dot(side, -bearing) < 0:
                    side = -side
                escape_dir = side + np.array([0.0, 0.0, 0.5])
                escape_dir /= np.linalg.norm(escape_dir)
            if out["escaping"]:
                a_cmd = circuit.p.escape_accel * escape_dir

        norm = np.linalg.norm(a_cmd)
        if norm > a_max:
            a_cmd = a_cmd * (a_max / norm)
        acc += dt / tau_act * (a_cmd - acc)
        vel += acc * dt
        pos += vel * dt
        obj += scenario.obj_vel * dt
        energy += float(a_cmd @ a_cmd) * dt

        clearance = np.linalg.norm(obj - pos) - scenario.obj_radius - DRONE_RADIUS
        min_clear = min(min_clear, clearance)
        if clearance <= 0.0:
            collided = True
        if record:
            traj.append(pos.copy())
            obj_traj.append(obj.copy())
        if collided:
            break

    return EpisodeResult(
        collided, scenario.threat, escaped, float(min_clear), energy, traj, obj_traj
    )
