"""Render what the drone's compound eye sees during a threat and during a near miss.

Every dot is one of the 1500 pixels of flydrone.vision, recorded in flight on the Crazyflie.
Left: brightness around the approaching ball. Middle: the OFF signal the circuit works with.
Right: the giant fiber's potential relative to its threshold, and the measured drift.

    python scripts/render_eye_gif.py --params results/study/pybullet-eye/fly_seed0.json
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from PIL import Image  # noqa: E402

from flydrone.circuits import load_params  # noqa: E402
from flydrone.sim.pybullet_env import EYE_EVERY, PyBulletThrowEnv  # noqa: E402
from flydrone.sim.toy import HOME, make_scenario  # noqa: E402
from flydrone.vision import fibonacci_sphere  # noqa: E402

BG, PANEL, INK, DIM, FIRE, DRIFT = "#0A0C0F", "#11151A", "#E8EDF2", "#A7B1BD", "#C6FF3D", "#FF6B4A"
SKIP = 2  # show every second image
FOV = 75  # degrees shown around the ball's starting direction


def record(env, params, scenario, seed, pixels):
    """Fly one throw; return the result and the eye's state at every image."""
    log = []

    def probe(sensor, signals, out, clearance):
        log.append((sensor.image.copy(), sensor.off.copy(), signals[2],
                    out["v_gf"] / params.threshold, log[-1][4] if log and log[-1][4] is not None
                    else (len(log) if out["fired_now"] else None)))

    r = env.run_episode(params, scenario, rng=np.random.default_rng(seed), eye=pixels, probe=probe,
                        settle=0.0)
    fired = next((i for i, x in enumerate(log) if x[4] is not None), None)
    end = len(log) if fired is None else fired + 60  # half a second of the escape is enough
    step = EYE_EVERY * SKIP
    shown = []
    for i in range(0, end, step):  # keep the highest potential of the images left out
        image, off, drift, _, f = log[i]
        shown.append((image, off, drift, max(x[3] for x in log[i:min(i + step, end)]), f))
    return r, shown


def pick(env, params, seed, pixels):
    """First dodged big threat and first ignored near miss."""
    rng = np.random.default_rng(seed)
    found = {}
    for i in range(300):
        sc = make_scenario(rng)
        if sc.threat in found or sc.obj_radius < 0.2 or abs(sc.obj_start[2] - HOME[2]) > 1.5:
            continue
        r, log = record(env, params, sc, i, pixels)
        if (sc.threat and r.escaped and not r.collided) or (not sc.threat and not r.escaped):
            found[sc.threat] = (sc, r, log)
        if len(found) == 2:
            return found[True], found[False]
    raise RuntimeError("no suitable throws; try another --seed")


def flat_view(scenario, dirs):
    """Azimuth/elevation (degrees) of every pixel, relative to where the ball starts."""
    d = scenario.obj_start - HOME
    az = np.arctan2(dirs[:, 1], dirs[:, 0]) - np.arctan2(d[1], d[0])
    az = np.degrees((az + np.pi) % (2 * np.pi) - np.pi)
    el = np.degrees(np.arcsin(dirs[:, 2]))
    keep = (abs(az) < FOV) & (abs(el) < FOV * 0.62)
    return az[keep], el[keep], keep


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--params", type=Path, required=True, help="params JSON or study record")
    ap.add_argument("--out", type=Path, default=Path("results/eye_demo.gif"))
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--pixels", type=int, default=1500)
    args = ap.parse_args()
    d = json.loads(args.params.read_text())
    params = load_params(d.get("params", d))
    dirs = fibonacci_sphere(args.pixels)
    env = PyBulletThrowEnv()
    rows = pick(env, params, args.seed, args.pixels)
    env.close()

    plt.rcParams.update({"font.family": "DejaVu Sans", "text.color": INK, "font.size": 9})
    fig, axes = plt.subplots(2, 3, figsize=(9, 5.4), dpi=100, facecolor=BG,
                             gridspec_kw={"width_ratios": [1.25, 1.25, 1], "hspace": 0.32,
                                          "wspace": 0.08, "left": 0.02, "right": 0.97,
                                          "top": 0.90, "bottom": 0.09})
    art = []
    for (sc, _, log), ax, name in zip(rows, axes, ("Collision course", "Near miss"), strict=True):
        az, el, keep = flat_view(sc, dirs)
        size = 40 * 1500 / args.pixels
        a = ax[0].scatter(az, el, c=np.zeros(len(az)), s=size, cmap="gray", vmin=0, vmax=0.95, marker="h")
        b = ax[1].scatter(az, el, c=np.zeros(len(az)), s=size, cmap="inferno", vmin=0, vmax=0.4, marker="h")
        for x, title in zip(ax[:2], (f"{name}: what the eye sees", "OFF signal"), strict=True):
            x.set(xlim=(-FOV, FOV), ylim=(-FOV * 0.62, FOV * 0.62), xticks=[], yticks=[],
                  facecolor=PANEL)
            x.set_title(title, loc="left", color=INK, fontsize=10)
        t = np.arange(len(log)) * EYE_EVERY * SKIP / 120
        x = ax[2]
        x.set(xlim=(0, t[-1]), ylim=(0, 1.6), facecolor=PANEL, yticks=[])
        x.axhline(1, color=DIM, lw=0.8, ls=":")
        x.text(t[-1] * 0.02, 1.03, "firing threshold", color=DIM, fontsize=8)
        x.tick_params(colors=DIM, labelsize=8)
        x.set_xlabel("seconds", color=DIM, fontsize=8, labelpad=1)
        g, = x.plot([], [], color=FIRE, lw=2)
        w, = x.plot([], [], color=DRIFT, lw=1.4)
        msg = x.text(0.97, 0.93, "", transform=x.transAxes, ha="right", va="top", color=FIRE,
                     fontsize=12, fontweight="bold")
        for side in x.spines.values():
            side.set_visible(False)
        for y in ax[:2]:
            for side in y.spines.values():
                side.set_visible(False)
        art.append((a, b, g, w, msg, t, keep, log, name))
    axes[0][2].set_title("giant fiber", loc="left", color=FIRE, fontsize=10)
    axes[0][2].set_title("sideways drift", loc="right", color=DRIFT, fontsize=10)

    frames = []
    for i in range(max(len(r[2]) for r in rows) + 24):
        for a, b, g, w, msg, t, keep, log, _ in art:
            k = min(i, len(log) - 1)
            image, off, _, _, fired = log[k]
            a.set_array(image[keep])
            b.set_array(off[keep])
            # The fiber fires once per throw: the signals after that are not used.
            fired_k = None if fired is None else fired // (EYE_EVERY * SKIP)
            upto = k + 1 if fired_k is None else min(k + 1, fired_k + 2)
            g.set_data(t[:upto], [min(max(r[3], 0), 1.5) for r in log[:upto]])
            w.set_data(t[:upto], [min(r[2] / 4, 1.5) for r in log[:upto]])
            msg.set_text("ESCAPE" if fired is not None else
                         "ignored" if k == len(log) - 1 else "")
        fig.canvas.draw()
        frames.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[..., :3]))
    # One palette for all frames, taken from a few of them, so that colours do not flicker.
    sample = Image.fromarray(np.vstack([np.asarray(f) for f in frames[:: max(1, len(frames) // 6)]]))
    palette = sample.quantize(96)
    frames = [f.quantize(palette=palette, dither=Image.Dither.NONE) for f in frames]
    args.out.parent.mkdir(parents=True, exist_ok=True)
    frames[0].save(args.out, save_all=True, append_images=frames[1:], duration=90, loop=0)
    print(f"wrote {args.out} ({len(frames)} frames, {args.out.stat().st_size / 1e6:.1f} MB)")


if __name__ == "__main__":
    main()
