"""Crazyflie 2.x in gym-pybullet-drones: a hovering drone and an object thrown at it.

Same throws (:class:`flydrone.sim.toy.Scenario`) and same result type
(:class:`flydrone.sim.toy.EpisodeResult`) as the toy simulator, so ``fitness.py`` and
``scripts/evolve.py`` work unchanged.

What changes compared with the toy simulator:
  * The drone is the Crazyflie 2.x model of gym-pybullet-drones (rigid body with motor
    thrust/torque, attitude dynamics, ground effect off), simulated by PyBullet at 240 Hz.
  * The "normal autopilot" is the built-in ``DSLPIDControl`` cascaded PID, holding the
    hover point. The circuit does not command motors: when the giant fiber fires it
    moves the PID's *target* sideways and up, like a high-level reflex.
  * After an escape the drone holds its new position (the toy sim flew back home).
  * Optional domain randomisation (``toy.add_disturbances``): a steady
    wind push and the weight of an unknown payload act on the body; the PID must reject
    them with its integral terms, and the warm-up hover is when it starts doing so.
  * Hitting the ground counts as a failure (``crashed``, also counted in ``collided``):
    a short, very strong escape makes the PID brake hard at the end point and the
    Crazyflie loses altitude, a limit the point-mass toy sim could not show.
  * Every throw goes on for SETTLE_S after the toy simulator would stop. Without it,
    evolution learns violent escapes whose crash comes just after the episode ends, and
    circuits that fire at objects already flying away (``settle=0`` reproduces that).

What stays simplified (stated in the README):
  * The thrown object flies straight at constant speed and is not a physics body;
    a hit is detected geometrically (sphere vs sphere of radius DRONE_RADIUS).
  * Vision is exact geometry plus noise (flydrone.sensing), or the 1500-pixel compound
    eye of flydrone.vision with ``eye=True``.

Requires Python >= 3.12 with ``gym-pybullet-drones`` installed (see docs/SETUP_WINDOWS.md).
"""

from __future__ import annotations

from collections.abc import Callable
from typing import Any

import numpy as np
import pybullet as p
from gym_pybullet_drones.envs.CtrlAviary import CtrlAviary
from gym_pybullet_drones.utils.enums import DroneModel, Physics

from flydrone.circuits import make_circuit
from flydrone.circuits.looming import LoomingParams
from flydrone.sim.fast_crazyflie import FastCrazyflie
from flydrone.sim.toy import DRONE_RADIUS, HOME, EpisodeResult, Scenario, make_sensor

PYB_FREQ = 240  # Hz, physics
CTRL_FREQ = 120  # Hz, PID + circuit (the toy sim ran at 100 Hz)
EYE_EVERY = 2  # control ticks per image: the pixel eye runs at 60 frames per second
WARMUP_S = 0.5  # s of hover before the throw starts (motors spin up, PID settles)
SETTLE_S = 2.0  # s flown on after the throw: does the drone recover, and stay calm?
GROUND_Z = 0.05  # m, below this the drone counts as crashed


def _segment_min_distance(rel0: np.ndarray, rel1: np.ndarray) -> float:
    """Closest approach of a relative position moving linearly from rel0 to rel1."""
    d = rel1 - rel0
    dd = float(d @ d)
    t = 0.0 if dd < 1e-12 else float(np.clip(-(rel0 @ d) / dd, 0.0, 1.0))
    return float(np.linalg.norm(rel0 + t * d))


class PyBulletThrowEnv:
    """One Crazyflie hovering at ``HOME``. Reused across episodes (creating it is slow)."""

    def __init__(self, gui: bool = False):
        self.env = CtrlAviary(
            drone_model=DroneModel.CF2X,
            num_drones=1,
            initial_xyzs=HOME.reshape(1, 3),
            initial_rpys=np.zeros((1, 3)),
            physics=Physics.PYB,
            pyb_freq=PYB_FREQ,
            ctrl_freq=CTRL_FREQ,
            gui=gui,
            obstacles=False,
            user_debug_gui=False,
        )
        self.dt = self.env.CTRL_TIMESTEP
        self.drone = FastCrazyflie(self.env)  # same physics and PID, without the overhead
        self.client = self.env.getPyBulletClient()

    def close(self) -> None:
        self.env.close()

    # -- rendering helpers ---------------------------------------------------------------
    def _add_sphere(self, radius: float, pos: np.ndarray, rgba: list[float]) -> int:
        """Visual-only sphere (no collision shape, mass 0): its motion is scripted."""
        vis = p.createVisualShape(p.GEOM_SPHERE, radius=radius, rgbaColor=rgba,
                                  physicsClientId=self.client)
        return p.createMultiBody(baseMass=0, baseVisualShapeIndex=vis,
                                 basePosition=pos.tolist(), physicsClientId=self.client)

    def _move(self, body: int, pos: np.ndarray) -> None:
        p.resetBasePositionAndOrientation(body, pos.tolist(), [0, 0, 0, 1],
                                          physicsClientId=self.client)

    @staticmethod
    def camera_for(scenario: Scenario, distance: float = 3.2) -> tuple[np.ndarray, np.ndarray]:
        """Eye and target so that the throw crosses the image from one side."""
        d = scenario.obj_start - HOME
        d[2] = 0.0
        d /= max(np.linalg.norm(d), 1e-9)
        side = np.array([-d[1], d[0], 0.0])
        target = HOME + 0.8 * d
        eye = target + distance * side + np.array([0.0, 0.0, 0.9])
        return eye, target

    def camera_frame(self, eye: np.ndarray, target: np.ndarray, width: int = 480,
                     height: int = 360) -> np.ndarray:
        """CPU-rendered RGB frame (TinyRenderer), usable without a display."""
        view = p.computeViewMatrix(eye.tolist(), target.tolist(), [0, 0, 1],
                                   physicsClientId=self.client)
        proj = p.computeProjectionMatrixFOV(fov=70, aspect=width / height, nearVal=0.05,
                                            farVal=50, physicsClientId=self.client)
        _, _, rgb, _, _ = p.getCameraImage(width, height, view, proj,
                                           renderer=p.ER_TINY_RENDERER,
                                           physicsClientId=self.client)
        return np.reshape(np.asarray(rgb, dtype=np.uint8), (height, width, 4))[:, :, :3]

    # -- one throw -----------------------------------------------------------------------
    def run_episode(
        self,
        params: LoomingParams | Any | None,
        scenario: Scenario,
        sensor_noise: float = 0.0,
        rng: np.random.Generator | None = None,
        record: bool = False,
        frames: list[np.ndarray] | None = None,
        frame_every: int = 4,
        eye: bool | int = False,
        bearing_noise: float = 0.0,
        settle: float = SETTLE_S,
        probe: Callable[..., None] | None = None,
    ) -> EpisodeResult:
        """Simulate one throw. ``params=None`` means PID hover only (no reflex).

        If ``frames`` is a list, CPU-rendered RGB frames are appended to it. With ``eye=True``
        the looming signals come from the pixels of a body-fixed compound eye. ``probe`` is
        called every tick as ``probe(sensor, signals, circuit_output, clearance)``.
        """
        drone = self.drone
        drone.reset()
        m, g = self.env.M, self.env.G
        # Wind and payload weight: a steady force the PID is not told about.
        drone.extra_force = (m * (np.asarray(scenario.wind_acc, dtype=float)
                                  - np.array([0.0, 0.0, g * scenario.payload]))).tolist()
        if frames is not None:
            ball = self._add_sphere(scenario.obj_radius, scenario.obj_start, [0.85, 0.2, 0.15, 1])
            # Translucent blue sphere = the drone's collision radius (the Crazyflie is tiny).
            marker = self._add_sphere(DRONE_RADIUS, drone.pos, [0.2, 0.4, 1.0, 0.35])
            cam, look_at = self.camera_for(scenario)

        dt = self.dt
        target = HOME.copy()
        zero = np.zeros(3)

        # Warm-up: hover until the PID has settled; the object waits at its start point.
        for _ in range(int(WARMUP_S / dt)):
            drone.step(target, zero)

        sensor = make_sensor(eye, sensor_noise, bearing_noise, rng)
        circuit = make_circuit(params)  # fly circuit or engineering baseline
        escape_dir = np.zeros(3)
        fire_pos = HOME.copy()
        t_escape = 0.0

        obj = scenario.obj_start.copy()
        collided = escaped = crashed = False
        energy = 0.0
        min_clear = np.inf
        traj, obj_traj = [], []
        prev_vel = drone.vel

        for k in range(int((scenario.duration + settle) / dt)):
            pos = drone.pos
            tgt, tvel = target, zero

            if circuit is not None:
                if not eye:
                    theta, dtheta, omega, bearing = sensor.step(pos, obj, scenario.obj_radius, dt)
                elif k % EYE_EVERY == 0 and (probe or not escaped):  # not needed after firing
                    theta, dtheta, omega, bearing = sensor.step(
                        pos, obj, scenario.obj_radius, dt * EYE_EVERY, rot=drone.rotation())
                out = circuit.step(theta, dtheta, omega, dt)
                if out["fired_now"]:
                    escaped = True
                    side = np.cross(bearing, [0.0, 0.0, 1.0])
                    if np.linalg.norm(side) < 1e-6:
                        side = np.array([1.0, 0.0, 0.0])
                    side /= np.linalg.norm(side)
                    if np.dot(side, -bearing) < 0:
                        side = -side
                    escape_dir = side + np.array([0.0, 0.0, 0.5])
                    escape_dir /= np.linalg.norm(escape_dir)
                    fire_pos = pos.copy()
                if escaped:
                    # Target slides along escape_dir with constant acceleration escape_accel
                    # for escape_time, then stays at the end point.
                    a, te = circuit.p.escape_accel, circuit.p.escape_time
                    t_escape = min(t_escape + dt, te)
                    target = fire_pos + escape_dir * 0.5 * a * t_escape**2
                    tgt = target
                    tvel = escape_dir * a * t_escape if out["escaping"] else zero

            drone.step(tgt, tvel)

            new_pos, new_vel = drone.pos, drone.vel
            acc = (new_vel - prev_vel) / dt
            prev_vel = new_vel
            energy += float(acc @ acc) * dt

            new_obj = obj + scenario.obj_vel * dt
            centre_dist = _segment_min_distance(obj - pos, new_obj - new_pos)
            clearance = centre_dist - scenario.obj_radius - DRONE_RADIUS
            min_clear = min(min_clear, clearance)
            obj = new_obj
            if new_pos[2] < GROUND_Z:
                crashed = True
            if clearance <= 0.0 or crashed:
                collided = True

            if probe is not None and circuit is not None:
                probe(sensor, (theta, dtheta, omega), out, clearance)
            if record:
                traj.append(new_pos.copy())
                obj_traj.append(obj.copy())
            if frames is not None:
                self._move(ball, obj)
                self._move(marker, new_pos)
                if k % frame_every == 0 or collided:
                    frames.append(self.camera_frame(cam, look_at))
            if collided:
                break

        if frames is not None:  # the simulation is reused: do not leave them for the next throw
            for body in (ball, marker):
                p.removeBody(body, physicsClientId=self.client)

        return EpisodeResult(
            collided, scenario.threat, escaped, float(min_clear), energy, traj, obj_traj, crashed
        )


_ENV: PyBulletThrowEnv | None = None


def run_episode(
    params: LoomingParams | Any | None,
    scenario: Scenario,
    sensor_noise: float = 0.0,
    rng: np.random.Generator | None = None,
    record: bool = False,
    eye: bool | int = False,
    bearing_noise: float = 0.0,
    settle: float = SETTLE_S,
) -> EpisodeResult:
    """Drop-in replacement for :func:`flydrone.sim.toy.run_episode` (one env per process)."""
    global _ENV
    if _ENV is None:
        _ENV = PyBulletThrowEnv(gui=False)
    return _ENV.run_episode(params, scenario, sensor_noise=sensor_noise, rng=rng, record=record,
                            eye=eye, bearing_noise=bearing_noise, settle=settle)
