"""Top view of one mission: compass only against compass + reflex, same goal and seed.

    python scripts/render_mission_gif.py --out results/mission/mission.gif

The mission shown is the first in which the drone without reflex is hit and the other one
survives (every ball is drawn the same size). How often that happens is in results/mission/summary.md, not in this animation.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from mission import MISSION_SEED, detectors  # noqa: E402
from PIL import Image  # noqa: E402

from flydrone.sim.mission import fly_mission  # noqa: E402
from flydrone.sim.pybullet_env import PyBulletThrowEnv  # noqa: E402

BG, PANEL, INK, DIM, OK, BAD = "#0A0C0F", "#11151A", "#E8EDF2", "#A7B1BD", "#C6FF3D", "#FF6B4A"
VIEW = 3.2  # m shown around the drone
EVERY = 12  # simulator ticks per frame (0.1 s)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fronts", type=Path, default=Path("results/fronts/fronts.json"))
    ap.add_argument("--reflex", choices=["fly", "engineering"], default="fly")
    ap.add_argument("--duration", type=float, default=24.0)
    ap.add_argument("--out", type=Path, default=Path("results/mission/mission.gif"))
    args = ap.parse_args()
    params = detectors(args.fronts)[f"Compass + {args.reflex} reflex"]
    env = PyBulletThrowEnv()
    for seed in range(MISSION_SEED, MISSION_SEED + 100):
        goal = float(np.random.default_rng(seed + 77).uniform(-np.pi, np.pi))
        runs = [fly_mission(env, p, goal, seed, args.duration, record=True)
                for p in (None, params)]
        if runs[1].survived and not runs[0].survived and runs[1].escapes >= 3:
            break
    else:
        raise RuntimeError("no suitable mission")
    env.close()

    plt.rcParams.update({"font.family": "DejaVu Sans", "text.color": INK})
    fig, axes = plt.subplots(1, 2, figsize=(9, 4.9), dpi=90, facecolor=BG)
    fig.subplots_adjust(0.02, 0.03, 0.98, 0.9, 0.05)
    art = []
    for ax, r, title in zip(axes, runs, ("Compass only", f"Compass + {args.reflex} reflex"),
                            strict=True):
        ax.set(facecolor=PANEL, xticks=[], yticks=[], aspect="equal")
        ax.set_title(title, loc="left", color=INK, fontsize=11)
        ax.spines[:].set_visible(False)
        path = np.array(r.path)
        for g in np.arange(-40, 41):  # a grid every metre shows the movement
            ax.axhline(g, color="#1E252D", lw=0.6, zorder=0)
            ax.axvline(g, color="#1E252D", lw=0.6, zorder=0)
        trail, = ax.plot([], [], color=OK, lw=1.6, alpha=0.8)
        jumps, = ax.plot([], [], "o", color=BAD, ms=5)
        drone = plt.Circle((0, 0), 0.12, color=INK, zorder=5)
        ball = plt.Circle((0, 0), 0.2, color=BAD, zorder=4)
        ax.add_patch(drone)
        ax.add_patch(ball)
        arrow = ax.annotate("", xy=(0, 0), xytext=(0, 0),
                            arrowprops={"arrowstyle": "->", "color": DIM, "lw": 1.6})
        msg = ax.text(0.03, 0.04, "", transform=ax.transAxes, color=INK, fontsize=11,
                      fontweight="bold")
        art.append((ax, r, path, trail, jumps, drone, ball, arrow, msg))

    frames = []
    for k in range(0, len(runs[1].path) + 10 * EVERY, EVERY):
        for ax, r, path, trail, jumps, drone, ball, arrow, msg in art:
            i = min(k, len(path) - 1)
            x, y = path[i, :2]
            ax.set(xlim=(x - VIEW, x + VIEW), ylim=(y - VIEW, y + VIEW))
            trail.set_data(path[: i + 1, 0], path[: i + 1, 1])
            fired = np.flatnonzero(r.fired[: i + 1])
            jumps.set_data(path[fired, 0], path[fired, 1])
            drone.center = (x, y)
            b = r.ball_path[i]
            ball.set_visible(b is not None)
            if b is not None:
                ball.center = (b[0], b[1])
            tip = np.array([np.cos(goal), np.sin(goal)])
            arrow.xy = (x + 2.9 * tip[0], y + 2.9 * tip[1])
            arrow.set_position((x + 2.2 * tip[0], y + 2.2 * tip[1]))
            if not r.survived and i == len(path) - 1:
                msg.set_text("HIT" if not r.crashed else "CRASHED")
                msg.set_color(BAD)
                drone.set_color(BAD)
            else:
                msg.set_text(f"{i / 120:4.1f} s   jumps: {len(fired)}")
        fig.canvas.draw()
        rgb = np.asarray(fig.canvas.buffer_rgba())[..., :3]
        frames.append(Image.fromarray(rgb).quantize(colors=64))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    frames[0].save(args.out, save_all=True, append_images=frames[1:], duration=80, loop=0,
                   optimize=True)
    print(f"seed {seed}: {len(frames)} frames, {args.out.stat().st_size / 1e6:.1f} MB")


if __name__ == "__main__":
    main()
