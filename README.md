# flydrone-evo

**Fruit-fly-brain-inspired escape reflex for a quadrotor, tuned with evolutionary algorithms.**

[![CI](https://github.com/ginesnf98-cell/flydrone-evo/actions/workflows/ci.yml/badge.svg)](https://github.com/ginesnf98-cell/flydrone-evo/actions/workflows/ci.yml)
![status](https://img.shields.io/badge/status-week%201%20of%204-orange)

![Toy simulator demo](results/toy_demo.gif)

A fruit fly escapes a looming swatter in tens of milliseconds using a tiny, well-mapped
circuit: two types of visual neurons (LPLC2, LC4) feed one command neuron (the Giant Fiber),
which triggers takeoff. This project copies that **circuit structure** onto a drone, then lets
**CMA-ES** tune its free parameters in simulation.

## Results so far (toy simulator)

Held-out test on 1000 random throws never seen during evolution (~70% on a collision course,
the rest near misses that should be ignored). Reproduce with `python scripts/evolve.py`
(~1 min on a 4-core laptop, no GPU).

| Controller | Collisions (threats) | False alarms (near misses) | Mean effort | Cost ↓ |
|---|---|---|---|---|
| Hover controller only | 100.0% | 0.0% | 0.0 | 68.40 |
| Hand-tuned circuit | 8.8% | 96.8% | 43.2 | 11.22 |
| **Evolved circuit** | **1.5%** | **0.6%** | 49.7 | **3.50** |

**Finding:** looming size and speed alone cannot tell "about to hit me" from "will pass close
by", so the hand-tuned circuit dodges almost everything. Evolution pushed the
*radial-motion-opponency* term (sideways drift of the object inhibits LPLC2) close to its upper
bound: the same mechanism that makes real LPLC2 neurons ultra-selective for looming
(Klapoetke et al. 2017).

> ⚠️ These numbers come from a deliberately simple point-mass simulator (see
> [limitations](#limitations)). Next step: the same circuit in
> [gym-pybullet-drones](https://github.com/learnsyslab/gym-pybullet-drones).

## How it works

```mermaid
flowchart LR
    A[Object position] --> S[Simulated eye<br/>angular size θ, expansion dθ/dt,<br/>drift ω]
    S -->|θ, ω| L[LPLC2<br/>size, with radial opponency]
    S -->|dθ/dt| C[LC4<br/>expansion speed]
    L --> G((Giant Fiber<br/>leaky integrator + threshold))
    C --> G
    G -->|fires| E[Escape manoeuvre<br/>sideways + up]
    P[Hover PD controller] --> M[Drone]
    E --> M
    CMA[CMA-ES] -. tunes 10 parameters .-> L & C & G & E
```

**Fitness (lower is better):** `100·collision + 10·false_alarm + 0.05·∫|a|²dt`, averaged over
40 randomised throws (size, speed, direction, sensor noise), with fresh throws each generation
to avoid overfitting.

## What is biological and what is not

| Part | Status |
|---|---|
| LPLC2 + LC4 → Giant Fiber topology | From the fly ([Ache et al. 2019](https://doi.org/10.1016/j.cub.2019.01.079)) |
| LPLC2 encodes size, LC4 encodes speed | From the fly (Ache et al. 2019) |
| Radial motion opponency in LPLC2 | From the fly ([Klapoetke et al. 2017](https://doi.org/10.1038/nature24626)), modelled crudely as a drift penalty |
| Weights, time constants, thresholds | **Not** measured: tuned by evolution. Connectome synapse counts can be used as a prior (`scripts/fetch_connectome.py`) |
| Escape manoeuvre | Engineering choice (a fly jumps; a drone sidesteps) |
| Vision | Exact geometry instead of rendered images (fast on CPU) |

This is a **connectome-informed** controller, not a simulation of the fly brain.

## Quickstart

Tested on Ubuntu (WSL2 on Windows) with Python 3.10 and 3.12. No GPU needed.
The PyBullet part needs Python 3.12+: see [docs/SETUP_WINDOWS.md](docs/SETUP_WINDOWS.md).

```bash
git clone https://github.com/ginesnf98-cell/flydrone-evo.git
cd flydrone-evo
python3 -m venv .venv && source .venv/bin/activate
pip install -e ".[dev,evo,viz]"
pytest                                   # 16 tests, < 2 s
python scripts/evolve.py --workers 4     # evolve + held-out table -> results/
python scripts/render_toy_gif.py         # results/toy_demo.gif
```

## Repository layout

```
src/flydrone/
  sensing.py            simulated looming features (θ, dθ/dt, drift)
  circuits/looming.py   LPLC2 + LC4 -> Giant Fiber escape circuit
  circuits/heading.py   EPG -> PFL3 goal-directed steering (central complex)
  sim/toy.py            fast point-mass simulator used for tests and prototyping
  fitness.py            cost function shared by all optimisers
scripts/                evolve.py, render_toy_gif.py, fetch_connectome.py
tests/                  pytest suite (run in CI on every push)
docs/PLAN.md            4-weekend roadmap
```

## Limitations

- Point-mass drone with actuator lag; no attitude dynamics, no aerodynamics.
- Thrown objects fly straight at constant speed.
- Vision is ideal geometry plus small noise, not a camera.
- One escape per episode; no recovery behaviour beyond the hover controller.

## Roadmap

See [docs/PLAN.md](docs/PLAN.md). In short: port to gym-pybullet-drones (Crazyflie model),
multi-objective evolution (NSGA-II: safety vs effort), connectome-derived weight priors,
and the central-complex steering circuit.

## Data and references

- Connectome data keeps its own licence (hemibrain: CC BY 4.0; FlyWire: CC BY-NC 4.0). See
  [data/connectome/README.md](data/connectome/README.md).
- Ache J.M. et al. (2019) Neural basis for looming size and velocity encoding in the
  *Drosophila* giant fiber escape pathway. *Curr. Biol.* 29:1073.
- Klapoetke N.C. et al. (2017) Ultra-selective looming detection from radial motion
  opponency. *Nature* 551:237.
- Mussells Pires P. et al. (2024) Converting an allocentric goal into an egocentric steering
  signal. *Nature* 626:808.
- Hagenaars J.J. et al. (2020) Evolved neuromorphic control for high speed divergence-based
  landings of MAVs. *IEEE RA-L* 5:6239.
- Panerati J. et al. (2021) Learning to fly: a Gym environment with PyBullet physics for
  reinforcement learning of multi-agent quadcopter control. *IROS*.

## License

Code: MIT (see [LICENSE](LICENSE)). Data: see above.
