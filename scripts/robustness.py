"""Robustness test: the same controllers on held-out throws with and without disturbances.

Disturbances (domain randomisation, see ``flydrone.sim.toy.add_disturbances``): a steady
horizontal wind push of 0-2 m/s² and an unknown payload of -10 % to +30 % of the drone's
mass. Neither the PID nor the circuit is told about them. The throws are identical in both
columns. Use it on PyBullet: the toy sim's PD has no integral term, so wind shifts the
toy drone off the aim point and changes which throws are threats.

Usage:
    python scripts/robustness.py --sim pybullet --out results/pybullet \
        --params "Evolved on the Crazyflie=results/pybullet/best_params.json" \
        --params "Evolved in the toy sim=results/best_params.json"
"""

from __future__ import annotations

import argparse
import json
from multiprocessing import Pool
from pathlib import Path

from flydrone import evolution
from flydrone.circuits.looming import LoomingParams


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", choices=["toy", "pybullet"], default="pybullet")
    ap.add_argument("--params", action="append", default=[], metavar="LABEL=PATH")
    ap.add_argument("--test-episodes", type=int, default=1000)
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--out", type=Path, default=Path("results/pybullet"))
    args = ap.parse_args()

    candidates: dict[str, LoomingParams | None] = {"PID autopilot only": None,
                                                   "Hand-tuned circuit": LoomingParams()}
    for item in args.params:
        label, path = item.split("=", 1)
        candidates[label] = LoomingParams(**json.loads(Path(path).read_text()))

    rows = {}
    for dist in (False, True):
        evolution.set_disturbances(dist)  # before the pool: forked workers inherit it
        with Pool(args.workers) as pool:
            for name, p in candidates.items():
                rows[(name, dist)] = evolution.test_report(
                    p, evolution.TEST_SEED, args.test_episodes, args.sim, pool)
                m = rows[(name, dist)]
                print(f"{name:35s} disturbances={dist!s:5s} coll {m['collision_rate']:.1%} "
                      f"FA {m['false_alarm_rate']:.1%} crash {m['crash_rate']:.1%}", flush=True)

    sim_txt = {"toy": "toy simulator", "pybullet": "PyBullet Crazyflie simulator"}[args.sim]
    lines = [
        f"Robustness, {sim_txt}: the same {args.test_episodes} held-out throws without and with "
        "disturbances (steady wind 0-2 m/s², payload -10 % to +30 %).",
        "",
        "| Controller | Collisions: calm → disturbed | False alarms: calm → disturbed "
        "| Crashes: calm → disturbed |",
        "|---|---|---|---|",
    ]
    for name in candidates:
        a, b = rows[(name, False)], rows[(name, True)]
        lines.append(
            f"| {name} | {a['collision_rate']:.1%} → {b['collision_rate']:.1%} "
            f"| {a['false_alarm_rate']:.1%} → {b['false_alarm_rate']:.1%} "
            f"| {a['crash_rate']:.1%} → {b['crash_rate']:.1%} |"
        )
    table = "\n".join(lines)
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "robustness.md").write_text(table + "\n")
    print("\n" + table)


if __name__ == "__main__":
    main()
