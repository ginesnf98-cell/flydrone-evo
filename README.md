<p align="center"><img src="docs/cover.png" width="100%" alt="flydrone-evo: (a) looming threat, (b) the connectome-informed LPLC2/LC4 to Giant Fiber circuit, (c) real CMA-ES cost curve over 80 generations on the Crazyflie"></p>

# flydrone-evo

**Fruit-fly-brain-inspired escape reflex for a quadrotor, tuned with evolutionary algorithms.**

[![CI](https://github.com/ginesnf98-cell/flydrone-evo/actions/workflows/ci.yml/badge.svg)](https://github.com/ginesnf98-cell/flydrone-evo/actions/workflows/ci.yml)
![status](https://img.shields.io/badge/status-weekend%203%20of%204-yellow)

![PyBullet demo: PID only vs PID + evolved circuit](results/pybullet_demo.gif)

*Crazyflie 2.x in PyBullet (gym-pybullet-drones), slowed down 2×. Blue sphere = the drone's
collision radius, red = the thrown object. Left: the PID autopilot alone. Right: the same
autopilot plus the evolved fly-inspired escape circuit, which dodges the threat and ignores
the near miss.*

A fruit fly escapes a looming swatter in tens of milliseconds using a tiny, well-mapped
circuit: two types of visual neurons (LPLC2, LC4) feed one command neuron (the Giant Fiber),
which triggers takeoff. This project copies that **circuit structure** onto a drone, then lets
**CMA-ES** tune its free parameters in simulation.

> 📊 **Visual status report (Spanish):** [open it in the browser](https://htmlpreview.github.io/?https://github.com/ginesnf98-cell/flydrone-evo/blob/main/report/status-report.html)
> · [single-file HTML](report/status-report.html) · [full-page screenshot](report/status-report.png)

## Results

Held-out test on 1000 random throws never seen during evolution (~70% on a collision course,
the rest near misses that should be ignored), on the **Crazyflie 2.x model of
gym-pybullet-drones** with its built-in cascaded PID as the autopilot. Reproduce with
`python scripts/evolve.py --sim pybullet --generations 80` (~65 min on a 4-core laptop, no GPU).

| Controller | Collisions (threats) | False alarms (near misses) | Crashes | Mean effort | Cost ↓ |
|---|---|---|---|---|---|
| PID autopilot only | 100.0% | 0.0% | 0.0% | 0.0 | 68.40 |
| Hand-tuned circuit | 21.5% | 98.4% | 2.0% | 199.1 | 29.57 |
| Circuit evolved in the toy sim, **unchanged** | 1.2% | 0.6% | 0.8% | 95.3 | 5.68 |
| **Circuit evolved on the Crazyflie** | **0.0%** | 9.5% | **0.0%** | **25.2** | **1.56** |

**Findings**

1. **Radial motion opponency is what removes false alarms.** Looming size and speed alone
   cannot tell "about to hit me" from "will pass close by", so the hand-tuned circuit dodges
   almost everything. Evolution pushes the opponency term (sideways drift of the object
   inhibits LPLC2) close to the top of its range (15 and 19 out of 20) in both simulators: the
   mechanism that makes real LPLC2 neurons ultra-selective for looming (Klapoetke et al.
   2017). The ablations below confirm it: every variant without opponency fires on 100% of near misses.
2. **The toy-simulator solution transfers.** Parameters evolved on a point mass in ~1 minute
   still dodge 98.8% of threats on the rigid-body Crazyflie with attitude dynamics and a real
   cascaded PID.
3. **The real drone dynamics change the optimal manoeuvre.** On the Crazyflie, a short and
   strong escape makes the PID brake hard at the end point and the drone can lose altitude
   and hit the ground (2% of hand-tuned episodes). Evolution found a gentle, long escape
   (1.8 m/s² for 0.9 s instead of 6 m/s² for 0.4 s) that is safer and uses 8× less effort,
   at the price of a few more false alarms.

### Robustness to wind and payload (domain randomisation)

The same 1000 held-out throws, without and with disturbances the controllers are not told
about: a steady wind push of 0–2 m/s² in a random direction and a payload of −10 % to +30 %
of the drone's mass (`scripts/robustness.py`). The last row was evolved with these
disturbances in training (`evolve.py --disturbances`).

| Controller | Collisions: calm → disturbed | False alarms: calm → disturbed | Crashes: calm → disturbed |
|---|---|---|---|
| PID autopilot only | 100.0% → 100.0% | 0.0% → 0.0% | 0.0% → 0.0% |
| Hand-tuned circuit | 21.5% → 23.2% | 98.4% → 98.1% | 2.0% → 1.1% |
| Evolved in the toy sim | 1.2% → 1.9% | 0.6% → 0.6% | 0.8% → 0.5% |
| Evolved on the Crazyflie (calm) | 0.0% → 1.5% | 9.5% → 10.4% | 0.0% → 0.0% |
| **Evolved on the Crazyflie with disturbances** | **0.0%** → 1.8% | **1.6%** → 1.9% | 0.0% → 0.1% |

All evolved circuits degrade gracefully (the PID's integral terms absorb most of the steady
push). Training with disturbances did not lower the disturbed collision rate, but it gave the
best-balanced circuit overall, also in calm air (0.0% collisions, 1.6% false alarms):
randomisation acted as a regulariser. One evolution seed per row, so treat the differences of
a few tenths of a percent as noise.

### Ablations (toy simulator)

Each variant evolved with the same budget (60 generations × 40 throws) and 3 evolution
seeds (mean ± std), tested on the same 1000 held-out throws (`scripts/ablations.py`):

| Variant | Collisions (threats) | False alarms (near misses) | Cost ↓ |
|---|---|---|---|
| Full circuit (LPLC2 + LC4 + opponency) | 1.2% ± 0.6% | 33.8% ± 46.8% | 4.87 ± 1.73 |
| No radial-motion opponency | 1.7% ± 1.0% | 100.0% ± 0.0% | 8.27 ± 1.14 |
| LPLC2 only (size, with opponency) | 3.1% ± 1.4% | 0.0% ± 0.0% | 4.34 ± 0.29 |
| LC4 only (expansion speed) | 2.4% ± 1.2% | 100.0% ± 0.0% | 8.28 ± 0.74 |

Opponency is necessary for selectivity; adding the LC4 speed channel lowers collisions further.
The large spread of the full circuit is honest: 2 of 3 seeds found the selective solution
(≤0.9% false alarms), one got stuck in the "always escape" local optimum. Evolution of this
landscape is not yet reliable; restarts (or more throws per evaluation) would help.

**On the Crazyflie** (one evolution seed per variant, 50 generations × 40 throws, same 1000
held-out throws; `results/pybullet/ablations.md`):

| Variant | Collisions (threats) | False alarms (near misses) | Cost ↓ |
|---|---|---|---|
| Full circuit (LPLC2 + LC4 + opponency) | 6.6% | 100.0% | 8.20 |
| No radial-motion opponency | 0.1% | 100.0% | 4.15 |
| LPLC2 only (size, with opponency) | 0.0% | 7.9% | 1.14 |
| LC4 only (expansion speed) | 0.0% | 100.0% | 4.63 |

Same conclusion: without opponency every variant escapes from 100% of near misses. With
this smaller budget the full circuit had not yet left the "always escape" basin; in the main
80-generation run its cost only dropped around generation 70 (`results/pybullet/history.csv`).
The 10-parameter search is slow to find the selective solution; the next table shows how
reliable the full budget is and what a better start point buys.

### How repeatable is the evolution? (Crazyflie, 1000 held-out throws)

| Run | Generations | Collisions | False alarms | Effort | Cost ↓ |
|---|---|---|---|---|---|
| From hand-tuned start, seed 0 (main result) | 80 | 0.0% | 9.5% | 25.2 | 1.56 |
| From hand-tuned start, seed 1 | 80 | 3.7% | 0.0% | 9.8 | 2.99 |
| **Warm start from the toy-evolved parameters** | **40** | 1.6% | 0.0% | 46.3 | 3.41 |

With 80 generations both seeds reach a selective circuit, but at different points of the
safety/effort trade-off (the NSGA-II front above shows the same spread). Starting from the
parameters evolved in the toy simulator (~1 min of compute) skips the "always escape" phase:
the cost is low from the first generation and half the budget is enough. Prototyping in a
cheap simulator and fine-tuning in the expensive one pays off.

### Does the fly help? An engineering baseline

Strip the neuron names and the circuit says "fire when the object grows fast and does not drift
sideways". Engineers know that rule without any fly: **time to contact** `τ = θ / (dθ/dt)`
(Lee 1976) plus **constant bearing, decreasing range**. `circuits/ttc_baseline.py` implements
it (τ threshold, bearing-rate gate, minimum size, low-pass filter; same escape, 6 parameters
instead of 10) and `scripts/evolve.py --model ttc` evolves it with the same budget.

| Cost ↓ (1000 held-out throws) | Fly-inspired circuit | Time-to-contact baseline |
|---|---|---|
| Toy simulator, seed 0 / 1 / 2 | 3.49 / 3.80 / 7.31 | **0.96 / 3.18 / 1.21** |
| Crazyflie, seed 0 (80 gen.) | **1.56** (0.0% coll., 9.5% FA) | 5.98 (3.1% coll., 100% FA) |
| Crazyflie, seed 1 (80 gen.) | **2.99** (3.7% coll., 0.0% FA) | 4.73 (6.4% coll., 0.0% FA) |

The result flips with the simulator. With the clean point-mass dynamics the textbook rule is
better and more reliable. On the Crazyflie, where the drone wobbles under its PID and the
measured expansion rate is noisier, the fly's separate size and speed channels win on both
seeds: τ divides by a small, noisy derivative, while LPLC2/LC4 add the two signals. Two seeds
are not proof, but the honest summary is that evolution rediscovers the classic collision rule
(LPLC2 opponency *is* the constant-bearing test) and the fly's way of computing it is the more
robust one on a real airframe model. Results: `results/toy_ttc/`, `results/pybullet_ttc_seed*/`.

### Safety vs effort (NSGA-II)

![Pareto front on the Crazyflie](results/pybullet/pareto.png)

Multi-objective evolution (`scripts/pareto.py`, pymoo NSGA-II, 30 generations × 24
individuals on the Crazyflie) returns the whole trade-off between collisions and control
effort instead of one weighted answer. Its safest point dodges 98.2% of held-out threats with
**0% false alarms** at effort 15.5, cheaper than the CMA-ES solution (0% collisions, 9.5% false
alarms, effort 25); the hand-tuned circuit (effort ~200) is far off the front. The toy-sim
front is in [results/pareto.png](results/pareto.png).

> ⚠️ All numbers are from simulation. Limits are listed [below](#limitations).

## How it works

```mermaid
flowchart LR
    A[Object position] --> S[Simulated eye<br/>angular size θ, expansion dθ/dt,<br/>drift ω]
    S -->|θ, ω| L[LPLC2<br/>size, with radial opponency]
    S -->|dθ/dt| C[LC4<br/>expansion speed]
    L --> G((Giant Fiber<br/>leaky integrator + threshold))
    C --> G
    G -->|fires| E[Escape manoeuvre<br/>sideways + up]
    P[Autopilot<br/>PID position hold] --> M[Drone]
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
| Is the fly needed? | Compared with an engineering time-to-contact rule [above](#does-the-fly-help-an-engineering-baseline) |

This is a **connectome-informed** controller, not a simulation of the fly brain.

## Quickstart

Tested on Ubuntu (WSL2 on Windows) with Python 3.10 and 3.12. No GPU needed.
The PyBullet part needs Python 3.12+: see [docs/SETUP_WINDOWS.md](docs/SETUP_WINDOWS.md).

```bash
git clone https://github.com/ginesnf98-cell/flydrone-evo.git
cd flydrone-evo
python3 -m venv .venv && source .venv/bin/activate
pip install -e ".[dev,evo,viz]"
pytest                                   # toy-sim tests, a few seconds
python scripts/evolve.py --workers 4     # evolve on the toy sim (~1 min) -> results/
python scripts/ablations.py --seeds 3    # ablation table (~20 min)
python scripts/pareto.py                 # NSGA-II front -> results/pareto.png
```

On the PyBullet Crazyflie (after installing gym-pybullet-drones, see
[docs/SETUP_WINDOWS.md](docs/SETUP_WINDOWS.md)):

```bash
python scripts/evolve.py --sim pybullet --generations 80 --out results/pybullet \
    --transfer-params results/best_params.json
python scripts/render_pybullet_gif.py    # results/pybullet_demo.gif (CPU renderer)
```

The toy-sim demo (top-down view) is in [results/toy_demo.gif](results/toy_demo.gif).

## Repository layout

```
src/flydrone/
  sensing.py            simulated looming features (θ, dθ/dt, drift)
  circuits/looming.py   LPLC2 + LC4 -> Giant Fiber escape circuit
  circuits/heading.py   EPG -> PFL3 goal-directed steering (central complex)
  sim/toy.py            fast point-mass simulator used for tests and prototyping
  sim/pybullet_env.py   Crazyflie 2.x in gym-pybullet-drones, same interface
  fitness.py            cost function shared by all optimisers
  evolution.py          CMA-ES loop, held-out tests, fixed-parameter ablations
scripts/                evolve.py, ablations.py, pareto.py, render_*_gif.py,
                        fetch_connectome.py
tests/                  pytest suite (run in CI on every push)
docs/PLAN.md            4-weekend roadmap
```

## Limitations

- PyBullet: rigid-body Crazyflie with motor thrust/torque and attitude dynamics, but no
  aerodynamic drag or downwash enabled; the toy sim is a point mass with actuator lag.
- Thrown objects fly straight at constant speed and are not physics bodies; a hit is
  detected geometrically (sphere of radius 10 cm around the drone).
- Vision is ideal geometry plus small noise, not a camera: the circuit gets angular size,
  expansion and drift directly. A real drone would need an event camera or optic flow.
- One escape per episode; after it the drone holds its new position.

## Roadmap

See [docs/PLAN.md](docs/PLAN.md). Done: toy sim, CMA-ES, port to gym-pybullet-drones,
NSGA-II, ablations. Next: domain randomisation (wind, mass), connectome-derived weight priors
(needs a free neuPrint token), and the central-complex steering circuit.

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
