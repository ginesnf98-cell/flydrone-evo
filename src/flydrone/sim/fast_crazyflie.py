"""The gym-pybullet-drones Crazyflie, stepped without its per-step overhead.

``CtrlAviary.reset`` reloads two URDF files for every episode and ``DSLPIDControl`` goes
through SciPy rotations and small-array NumPy on every tick; together they took most of the
run time. This module does the same arithmetic with plain floats on a drone loaded once.
Forces, gains, clipping and physics steps are those of the library (MIT licence);
``tests/test_pybullet_env.py`` checks the motor commands and a whole flight against it.
"""

from __future__ import annotations

from math import sqrt

import numpy as np
import pybullet as p


def _clip(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else hi if x > hi else x


class FastPID:
    """``DSLPIDControl`` for the CF2X with target roll/pitch/yaw rates and yaw equal to 0."""

    P_POS, I_POS, D_POS = (0.4, 0.4, 1.25), (0.05, 0.05, 0.05), (0.2, 0.2, 0.5)
    P_TOR, I_TOR, D_TOR = (70000.0, 70000.0, 60000.0), (0.0, 0.0, 500.0), (20000.0, 20000.0, 12000.0)
    MIXER = ((-0.5, -0.5, -1.0), (-0.5, 0.5, 1.0), (0.5, 0.5, -1.0), (0.5, -0.5, 1.0))
    I_POS_MAX, I_TOR_MAX = (2.0, 2.0, 0.15), (1.0, 1.0, 1500.0)

    def __init__(self, gravity_force: float, kf: float):
        self.gravity, self.kf = float(gravity_force), float(kf)
        self.reset()

    def reset(self) -> None:
        self.i_pos, self.i_rpy, self.last_rpy = [0.0] * 3, [0.0] * 3, (0.0, 0.0, 0.0)

    def rpm(self, dt: float, pos, quat, vel, target, target_vel) -> list[float]:
        r = p.getMatrixFromQuaternion(quat)
        rpy = p.getEulerFromQuaternion(quat)
        # Position loop -> desired thrust vector.
        f = [0.0] * 3
        for k in range(3):
            err = target[k] - pos[k]
            lim = self.I_POS_MAX[k]
            self.i_pos[k] = _clip(self.i_pos[k] + err * dt, -lim, lim)
            f[k] = (self.P_POS[k] * err + self.I_POS[k] * self.i_pos[k]
                    + self.D_POS[k] * (target_vel[k] - vel[k]))
        f[2] += self.gravity
        along = max(0.0, f[0] * r[2] + f[1] * r[5] + f[2] * r[8])
        thrust = (sqrt(along / (4 * self.kf)) - 4070.3) / 0.2685
        # Desired attitude: z along the thrust, x in the world xz-plane (yaw 0).
        n = sqrt(f[0] ** 2 + f[1] ** 2 + f[2] ** 2)
        zx, zy, zz = f[0] / n, f[1] / n, f[2] / n
        n = sqrt(zz**2 + zy**2)
        yy, yz = zz / n, -zy / n  # y = z cross (1, 0, 0), normalised; its x component is 0
        xx, xy, xz = yy * zz - yz * zy, yz * zx, -yy * zx  # x = y cross z
        # Attitude error: vee(Rd' R - R' Rd).
        rx, ry, rz = (r[0], r[3], r[6]), (r[1], r[4], r[7]), (r[2], r[5], r[8])
        dx, dy, dz = (xx, xy, xz), (0.0, yy, yz), (zx, zy, zz)

        def dot(a, b):
            return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]

        rot_e = (dot(dz, ry) - dot(rz, dy), dot(dx, rz) - dot(rx, dz), dot(dy, rx) - dot(ry, dx))
        tor = [0.0] * 3
        for k in range(3):
            rate_e = -(rpy[k] - self.last_rpy[k]) / dt
            lim = self.I_TOR_MAX[k]
            self.i_rpy[k] = _clip(self.i_rpy[k] - rot_e[k] * dt, -lim, lim)
            tor[k] = _clip(-self.P_TOR[k] * rot_e[k] + self.D_TOR[k] * rate_e
                           + self.I_TOR[k] * self.i_rpy[k], -3200.0, 3200.0)
        self.last_rpy = rpy
        return [0.2685 * _clip(thrust + m[0] * tor[0] + m[1] * tor[1] + m[2] * tor[2],
                               20000.0, 65535.0) + 4070.3 for m in self.MIXER]


class FastCrazyflie:
    """Steps the drone that an already built ``CtrlAviary`` has loaded."""

    def __init__(self, env):
        self.body, self.client = int(env.DRONE_IDS[0]), env.getPyBulletClient()
        self.kf, self.km, self.max_rpm = float(env.KF), float(env.KM), float(env.MAX_RPM)
        self.start = env.INIT_XYZS[0].tolist()
        self.substeps, self.dt = int(env.PYB_STEPS_PER_CTRL), float(env.CTRL_TIMESTEP)
        self.pid = FastPID(env.GRAVITY, env.KF)
        self.extra_force = [0.0, 0.0, 0.0]  # N, world frame, at the centre of mass
        self.reset()

    def reset(self) -> None:
        p.resetBasePositionAndOrientation(self.body, self.start, [0, 0, 0, 1],
                                          physicsClientId=self.client)
        p.resetBaseVelocity(self.body, [0, 0, 0], [0, 0, 0], physicsClientId=self.client)
        self.pid.reset()
        self._read()

    def _read(self) -> None:
        pos, self.quat = p.getBasePositionAndOrientation(self.body, physicsClientId=self.client)
        vel, _ = p.getBaseVelocity(self.body, physicsClientId=self.client)
        self.pos, self.vel = np.array(pos), np.array(vel)

    def rotation(self) -> np.ndarray:
        """Body-to-world rotation matrix."""
        return np.reshape(p.getMatrixFromQuaternion(self.quat), (3, 3))

    def step(self, target: np.ndarray, target_vel: np.ndarray) -> None:
        """One control tick: PID, then the physics substeps with those motor speeds."""
        rpm = self.pid.rpm(self.dt, self.pos.tolist(), self.quat, self.vel.tolist(),
                           target.tolist(), target_vel.tolist())
        sq = [_clip(w, 0.0, self.max_rpm) ** 2 for w in rpm]
        z_torque = self.km * (-sq[0] + sq[1] - sq[2] + sq[3])
        body, client, push = self.body, self.client, any(self.extra_force)
        for _ in range(self.substeps):
            for i in range(4):
                p.applyExternalForce(body, i, [0, 0, sq[i] * self.kf], [0, 0, 0], p.LINK_FRAME,
                                     physicsClientId=client)
            p.applyExternalTorque(body, 4, [0, 0, z_torque], p.LINK_FRAME, physicsClientId=client)
            if push:
                pos, _ = p.getBasePositionAndOrientation(body, physicsClientId=client)
                p.applyExternalForce(body, -1, self.extra_force, pos, p.WORLD_FRAME,
                                     physicsClientId=client)
            p.stepSimulation(physicsClientId=client)
        self._read()
