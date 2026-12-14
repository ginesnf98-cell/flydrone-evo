"""Render a top-down GIF of the toy simulator: hand-tuned vs evolved circuit.

Row 1: an object on a collision course. Row 2: an object that will miss.
A good reflex dodges the first and ignores the second.

Usage:
    pip install -e ".[viz]"
    python scripts/render_toy_gif.py --params results/best_params.json --out results/toy_demo.gif
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.animation import FuncAnimation, PillowWriter  # noqa: E402

from flydrone.circuits.looming import LoomingParams  # noqa: E402
from flydrone.sim.toy import HOME, make_scenario, run_episode  # noqa: E402


def pick_scenario(threat: bool, seed: int):
    rng = np.random.default_rng(seed)
    return make_scenario(rng, threat=threat)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--params", type=Path, default=Path("results/best_params.json"))
    ap.add_argument("--out", type=Path, default=Path("results/toy_demo.gif"))
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--fps", type=int, default=25)
    args = ap.parse_args()

    evolved = LoomingParams(**json.loads(args.params.read_text()))
    controllers = {"Hand-tuned circuit": LoomingParams(), "Evolved circuit": evolved}
    scenarios = {"Collision course": pick_scenario(True, args.seed),
                 "Near miss": pick_scenario(False, args.seed + 1)}

    runs = {}
    for sname, sc in scenarios.items():
        for cname, p in controllers.items():
            runs[(sname, cname)] = (run_episode(p, sc, record=True), sc)

    fig, axes = plt.subplots(2, 2, figsize=(8, 8))
    artists = []
    for (i, sname), (j, cname) in [(a, b) for a in enumerate(scenarios) for b in enumerate(controllers)]:
        ax = axes[i, j]
        res, sc = runs[(sname, cname)]
        ax.set_xlim(HOME[0] - 4, HOME[0] + 4)
        ax.set_ylim(HOME[1] - 4, HOME[1] + 4)
        ax.set_aspect("equal")
        ax.set_xticks([])
        ax.set_yticks([])
        if res.collided:
            verdict = "HIT"
        elif res.false_alarm:
            verdict = "false alarm (needless dodge)"
        else:
            verdict = "dodged" if res.escaped else "held position"
        ax.set_title(f"{cname}\n{sname}: {verdict}", fontsize=10,
                     color="crimson" if res.collided or res.false_alarm else "seagreen")
        (drone_tr,) = ax.plot([], [], color="tab:blue", lw=1.5)
        (obj_tr,) = ax.plot([], [], color="tab:orange", lw=1, ls="--")
        drone = plt.Circle((0, 0), 0.1, color="tab:blue")
        obj = plt.Circle((0, 0), sc.obj_radius, color="tab:orange")
        ax.add_patch(drone)
        ax.add_patch(obj)
        artists.append((res, drone_tr, obj_tr, drone, obj))

    n_frames = max(len(a[0].trajectory) for a in artists)
    step = 2  # every 2nd sim step (dt=0.01 s) -> 50 Hz sim time per frame pair

    def update(k):
        idx = k * step
        out = []
        for res, drone_tr, obj_tr, drone, obj in artists:
            t = min(idx, len(res.trajectory) - 1)
            d = np.array(res.trajectory[: t + 1])
            o = np.array(res.obj_trajectory[: t + 1])
            drone_tr.set_data(d[:, 0], d[:, 1])
            obj_tr.set_data(o[:, 0], o[:, 1])
            drone.center = d[-1, :2]
            obj.center = o[-1, :2]
            out += [drone_tr, obj_tr, drone, obj]
        return out

    fig.suptitle("Fly-inspired looming escape (toy sim, top view)", fontsize=12)
    fig.tight_layout()
    anim = FuncAnimation(fig, update, frames=n_frames // step + 10, blit=True)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    anim.save(args.out, writer=PillowWriter(fps=args.fps))
    print(f"Saved {args.out}")


if __name__ == "__main__":
    main()
