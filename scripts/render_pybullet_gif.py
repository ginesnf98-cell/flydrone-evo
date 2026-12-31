"""Render the PyBullet demo GIF: PID only vs PID + evolved circuit, threat vs near miss.

Frames come from PyBullet's CPU renderer (TinyRenderer), so no display or GPU is needed.
The scenes are picked automatically from a seed: the first collision-course throw that
hits the PID-only drone, and the first near miss.

Usage (inside WSL2, with gym-pybullet-drones installed):
    python scripts/render_pybullet_gif.py --params results/pybullet/best_params.json \\
        --out results/pybullet_demo.gif
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from flydrone.circuits.looming import LoomingParams
from flydrone.sim.pybullet_env import PyBulletThrowEnv
from flydrone.sim.toy import make_scenario

PANEL = (400, 300)


def find_scenarios(env: PyBulletThrowEnv, params: LoomingParams, seed: int):
    """A threat the reflex dodges (and the PID alone does not), plus a near miss."""
    rng = np.random.default_rng(seed)
    threat = miss = None
    for _ in range(200):
        s = make_scenario(rng)
        if s.threat and threat is None:
            if env.run_episode(None, s).collided and not env.run_episode(params, s).collided:
                threat = s
        elif not s.threat and miss is None:
            miss = s
        if threat is not None and miss is not None:
            return threat, miss
    raise RuntimeError("no suitable scenarios found; try another --seed")


def label(img: np.ndarray, lines: list[str], colour=(255, 255, 255)) -> Image.Image:
    im = Image.fromarray(img).resize(PANEL)
    d = ImageDraw.Draw(im)
    try:
        font = ImageFont.truetype("DejaVuSans-Bold.ttf", 15)
    except OSError:
        font = ImageFont.load_default()
    for i, text in enumerate(lines):
        y = 6 + 19 * i
        d.text((9, y + 1), text, fill=(0, 0, 0), font=font)
        d.text((8, y), text, fill=colour if i > 0 else (255, 255, 255), font=font)
    return im


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--params", type=Path, default=Path("results/pybullet/best_params.json"))
    ap.add_argument("--out", type=Path, default=Path("results/pybullet_demo.gif"))
    ap.add_argument("--seed", type=int, default=3)
    ap.add_argument("--slowmo", type=float, default=2.0, help="playback slow-down factor")
    args = ap.parse_args()

    params = LoomingParams(**json.loads(args.params.read_text()))
    env = PyBulletThrowEnv()
    threat, miss = find_scenarios(env, params, args.seed)

    panels = []  # (frames, title, outcome, colour)
    for sname, sc in [("Collision course", threat), ("Near miss", miss)]:
        for cname, p in [("PID only", None), ("PID + evolved circuit", params)]:
            frames: list[np.ndarray] = []
            r = env.run_episode(p, sc, frames=frames, frame_every=4, settle=0.8)
            if r.collided:
                outcome, colour = ("CRASHED" if r.crashed else "HIT"), (255, 80, 80)
            elif r.escaped:
                outcome, colour = "dodged", (120, 255, 120)
            else:
                outcome, colour = ("ignored (correct)" if not sc.threat else "not hit"), (120, 255, 120)
            panels.append((frames, f"{sname} | {cname}", outcome, colour))
    env.close()

    n = max(len(f) for f, *_ in panels) + 15  # hold the last frame ~0.5 s
    gif = []
    for i in range(n):
        canvas = Image.new("RGB", (PANEL[0] * 2, PANEL[1] * 2))
        for k, (frames, title, outcome, colour) in enumerate(panels):
            done = i >= len(frames) - 1
            img = frames[min(i, len(frames) - 1)]
            lines = [title] + ([outcome] if done else [])
            canvas.paste(label(img, lines, colour), ((k % 2) * PANEL[0], (k // 2) * PANEL[1]))
        gif.append(canvas)

    # One palette for all frames, taken from a few of them, so that colours do not change.
    step = max(1, len(gif) // 6)
    sample = Image.fromarray(np.vstack([np.asarray(f) for f in gif[::-step]]))
    palette = sample.quantize(255)
    gif = [f.quantize(palette=palette, dither=Image.Dither.NONE) for f in gif]

    frame_ms = int(1000 * 4 / 120 * args.slowmo)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    gif[0].save(args.out, save_all=True, append_images=gif[1:], duration=frame_ms, loop=0,
                optimize=True)
    print(f"wrote {args.out} ({len(gif)} frames, {args.out.stat().st_size / 1e6:.1f} MB)")


if __name__ == "__main__":
    main()
