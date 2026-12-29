"""A small compound eye: looming signals computed from pixels instead of from geometry.

:class:`CompoundEye` is a drop-in replacement for :class:`flydrone.sensing.LoomingSensor`.
The simulator still knows where the object is, but only to *render* it: each control tick
the eye ray-casts one brightness value per ommatidium, and everything the circuit receives
(size, expansion, drift and even the bearing used to choose the escape side) is computed
from those brightness values.

Rendering
    ``N_OMMATIDIA`` = 1500 viewing directions spread evenly over the sphere, ~5 degrees
    apart, about the number and spacing of a fruit fly's two eyes together. A dark ball in
    front of a brighter, textured, distant background; photon noise on every pixel. The eye
    is fixed to the body, so when the drone tilts the background moves over the eye.

Processing (loosely following the fly's OFF pathway)
    1. Photoreceptors: fast low-pass filter, compared with a slowly adapting background.
    2. OFF signal: how much darker than its background each pixel is, minus a threshold.
    3. Focus: the most active neighbourhood picks a receptive field, as if the most active
       cell of the LPLC2 population won.
    4. Size = summed darkness. Expansion = its rate of change. Drift = darkening on one side
       of the focus minus the other, along two axes. An expanding dark disc darkens all
       sides at once and cancels; a translating one darkens its front and brightens its
       back. This plays the role of LPLC2's radial motion opponency.

Not modelled: optics of real ommatidia, T4/T5 motion detectors, colour, other moving objects,
bright objects, or parallax of a nearby background.
"""

from __future__ import annotations

from functools import lru_cache

import numpy as np

from flydrone.sensing import angular_size

N_OMMATIDIA = 1500  # default: ~5.2 degrees apart, like a fruit fly
PHOTON_NOISE = 0.01  # brightness units, per pixel and tick
OBJECT_LUM = 0.10
BACKGROUND_LUM = 0.60
TEXTURE = 0.12  # amplitude of the background texture
TAU_PHOTO = 0.010  # s, photoreceptor low-pass
TAU_ADAPT = 1.0  # s, background adaptation
OFF_THRESHOLD = 0.05
TAU_DRIFT = 0.03  # s, low-pass on the drift signal
FIELD_COS = float(np.cos(np.radians(45)))  # receptive-field radius around the focus


def fibonacci_sphere(n: int) -> np.ndarray:
    """``n`` nearly evenly spaced unit vectors."""
    i = np.arange(n) + 0.5
    z = 1 - 2 * i / n
    phi = np.pi * (1 + 5**0.5) * i
    r = np.sqrt(1 - z**2)
    return np.stack([r * np.cos(phi), r * np.sin(phi), z], axis=1)


# float32 throughout: accurate enough and about three times faster.
@lru_cache(maxsize=4)
def _layout(n: int) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    """Directions, their transpose, each one's 7 nearest (with itself) and the spacing."""
    dirs = fibonacci_sphere(n).astype(np.float32)
    near = np.concatenate([np.argpartition(-(part @ dirs.T), 6, axis=1)[:, :7].copy()
                           for part in np.array_split(dirs, max(1, n // 500))])
    return dirs, dirs.T.copy(), near, float(np.sqrt(4 * np.pi / n))


class CompoundEye:
    """Same ``step`` contract as LoomingSensor: ``(theta, dtheta, omega, bearing)``."""

    def __init__(self, rng: np.random.Generator | None = None,
                 photon_noise: float = PHOTON_NOISE,
                 n_ommatidia: int = N_OMMATIDIA):
        self.n = n_ommatidia
        self.dirs, self._dirs_t, self._neighbours, self.spacing = _layout(n_ommatidia)
        self.rng = rng if rng is not None else np.random.default_rng()
        self.photon_noise = photon_noise
        # Random smooth panorama, different in every episode.
        waves = self.rng.normal(size=(8, 3))
        waves *= (self.rng.uniform(2.0, 8.0, size=8) / np.linalg.norm(waves, axis=1))[:, None]
        self._waves = waves
        self._phases = self.rng.uniform(0, 2 * np.pi, size=(8, 1)).astype(np.float32)
        self._static_bg = self._background(np.eye(3))
        self.reset()

    def reset(self) -> None:
        self._photo: np.ndarray | None = None
        self._theta = 0.0
        self._drift = np.zeros(3)
        self._bearing = np.array([1.0, 0.0, 0.0])
        self.off = np.zeros(self.n, np.float32)
        self.image = self._static_bg

    def _background(self, rot: np.ndarray) -> np.ndarray:
        waves = np.cos((self._waves @ rot).astype(np.float32) @ self._dirs_t + self._phases)
        return BACKGROUND_LUM + (TEXTURE / 2) * waves.sum(axis=0)  # 8 cosines: std 2

    def render(self, rel: np.ndarray, radius: float, rot: np.ndarray | None) -> np.ndarray:
        """One brightness per ommatidium. ``rot`` = body-to-world rotation matrix."""
        if rot is None:
            bg, rel_body = self._static_bg, rel
        else:
            bg, rel_body = self._background(rot), rot.T @ rel
        dist = float(np.linalg.norm(rel))
        half = angular_size(dist, radius) / 2
        cos_angle = self.dirs @ (rel_body / max(dist, 1e-9)).astype(np.float32)
        seen = np.flatnonzero(cos_angle > np.cos(min(np.pi, half + self.spacing / 2)))
        angle = np.arccos(np.clip(cos_angle[seen], -1.0, 1.0))
        # Fraction of each pixel covered by the ball: a disc with an edge one pixel wide,
        # scaled down when the ball is smaller than a pixel so that its area is right.
        cover = np.clip((half - angle) / self.spacing + 0.5, 0.0, 1.0)
        if half < self.spacing / 2:
            cover *= min(1.0, 3 * self.spacing * half**2 / (half + self.spacing / 2) ** 3)
        image = self.rng.standard_normal(self.n, dtype=np.float32)
        image *= self.photon_noise
        image += bg
        image[seen] += (OBJECT_LUM - bg[seen]) * cover
        return image

    def step(self, drone_pos: np.ndarray, obj_pos: np.ndarray, obj_radius: float, dt: float,
             rot: np.ndarray | None = None) -> tuple[float, float, float, np.ndarray]:
        rel = np.asarray(obj_pos, dtype=float) - np.asarray(drone_pos, dtype=float)
        self.image = image = self.render(rel, obj_radius, rot)
        # From here on only `image` is used (and the attitude, which a drone's IMU gives).
        if self._photo is None:
            self._photo, self._adapt = image.copy(), image.copy()
            return 0.0, 0.0, 0.0, self._bearing
        self._photo += min(1.0, dt / TAU_PHOTO) * (image - self._photo)
        self._adapt += dt / TAU_ADAPT * (image - self._adapt)
        prev_off = self.off
        self.off = off = np.maximum(0.0, self._adapt - self._photo - OFF_THRESHOLD)

        # Only pixels that are active now or were a tick ago matter: far fewer than 1500.
        lit = np.flatnonzero(off)
        peak = lit[np.argmax(off[self._neighbours[lit]].sum(axis=1))] if lit.size else 0
        near = np.flatnonzero(off + prev_off)
        field = near[self.dirs[near] @ self.dirs[peak] > FIELD_COS]
        active = off[field]
        total = float(active.sum())
        if total <= 1e-6:
            dtheta, self._theta = -self._theta / dt, 0.0
            self._drift *= max(0.0, 1 - dt / TAU_DRIFT)
            return 0.0, dtheta, float(np.linalg.norm(self._drift)), self._bearing

        dirs = self.dirs[field]
        focus = active @ dirs
        focus = focus / np.linalg.norm(focus)
        contrast = BACKGROUND_LUM - OBJECT_LUM
        theta = 2 * float(np.sqrt(total / contrast * self.spacing**2 / np.pi))
        dtheta = (theta - self._theta) / dt
        self._theta = theta

        # Opponency: first moment of the darkening around the focus (rad/s).
        change = (active - prev_off[field]) / dt
        moment = change @ (dirs - (dirs @ focus)[:, None] * focus) / total
        self._drift += min(1.0, dt / TAU_DRIFT) * (moment - self._drift)

        self._bearing = focus if rot is None else rot @ focus
        return theta, dtheta, float(np.linalg.norm(self._drift)), self._bearing
