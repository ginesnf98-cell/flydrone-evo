<p align="center"><img src="docs/cover.png" width="100%" alt="flydrone-evo: (a) looming threat, (b) the connectome-informed LPLC2/LC4 to Giant Fiber circuit, (c) real CMA-ES cost curve over 80 generations on the Crazyflie"></p>

# flydrone-evo

**Fruit-fly-brain-inspired escape reflex for a quadrotor, tuned with evolutionary algorithms.**

[![CI](https://github.com/ginesnf98-cell/flydrone-evo/actions/workflows/ci.yml/badge.svg)](https://github.com/ginesnf98-cell/flydrone-evo/actions/workflows/ci.yml)
![status](https://img.shields.io/badge/status-weekend%204%20of%204-yellow)

![PyBullet demo: PID only vs PID + evolved circuit](results/pybullet_demo.gif)

*Crazyflie 2.x in PyBullet (gym-pybullet-drones), slowed down 2×. Blue sphere = the drone's
collision radius, red = the thrown object. Left: the PID autopilot alone. Right: the same
autopilot plus the evolved fly-inspired escape circuit, which dodges the threat and ignores
the near miss. One picked example of each; the rates are in the tables below.*

A fruit fly escapes a looming swatter in tens of milliseconds using a tiny, well-mapped
circuit: two types of visual neurons (LPLC2, LC4) feed one command neuron (the Giant Fiber),
which triggers takeoff. This project copies that **circuit structure** onto a drone, then lets
**CMA-ES** tune its free parameters in simulation.

> 📊 **Visual status report (Spanish):** [open it in the browser](https://htmlpreview.github.io/?https://github.com/ginesnf98-cell/flydrone-evo/blob/main/report/status-report.html)
> · [single-file HTML](report/status-report.html) · [full-page screenshot](report/status-report.png)

## Results

**In short**

1. Evolution finds a gentle reflex that dodges all 1000 held-out throws on a simulated Crazyflie
   (4.7% false alarms) **when the measurements are nearly perfect**.
2. The idea from the fly that matters is **opponency**: ignore what drifts sideways. Without it,
   every circuit escapes from almost everything.
3. With realistic noise, a **textbook engineering rule beats the plain fly circuit**.
   With noisy geometry its advantage is a low-pass filter: give the fly the same filter, let drift
   also inhibit its speed channel, and the two are level. With a sharp pixel eye the rule stays
   ahead.
4. A fly-sized eye is too blurry for a drone: it needs about 0.55 s to get out of the way, the
   fly only milliseconds.

### Main result: ideal measurements

1000 random throws never seen during evolution (~70% on a collision course, the rest near misses
that should be ignored), on the **Crazyflie 2.x model of gym-pybullet-drones** with its cascaded
PID as the autopilot. The drone keeps flying for 2 s after each throw, so a crash after the dodge
counts. Reproduce with `python scripts/evolve.py --sim pybullet --generations 80` (about half an
hour on a 4-core laptop, no GPU).

| Controller | Collisions (threats) | False alarms (near misses) | Crashes | Mean effort | Cost ↓ |
|---|---|---|---|---|---|
| PID autopilot only | 100.0% | 0.0% | 0.0% | 0.0 | 68.40 |
| Hand-tuned circuit | 74.9% | 96.8% | 59.1% | 1946.0 | 172.56 |
| Circuit evolved in the toy sim, unchanged | 49.9% | 0.9% | 34.1% | 1208.2 | 94.64 |
| **Circuit evolved on the Crazyflie** | **0.0%** | 4.7% | **0.0%** | **20.1** | **1.15** |

Collisions include crashes into the ground.

- **The toy simulator is not enough.** On a point mass, short violent escapes look perfect. The
  real attitude dynamics make the drone overshoot and fall: one throw in three ends on the ground.
- **Evolution on the Crazyflie finds a gentle escape** instead: 2.0 m/s² for 0.73 s, against the
  hand-tuned 6 m/s² for 0.4 s.
- **It is not reliable yet.** The next table shows how much the outcome depends on luck.

| Same setting, other runs | Generations | Collisions | False alarms | Crashes | Cost ↓ |
|---|---|---|---|---|---|
| Hand-tuned start, seed 0 (main result) | 80 | 0.0% | 4.7% | 0.0% | 1.15 |
| Hand-tuned start, seed 1 | 80 | 0.0% | 24.4% | 0.0% | 1.72 |
| Start from the toy-evolved circuit | 40 | 0.0% | 61.7% | 0.0% | 3.01 |

> **Correction (31 Dec 2026).** Until 29 December the simulator stopped 0.8 s after the ball had
> passed, and evolution exploited it: some circuits dodged and then crashed just after the
> recording ended. Every Crazyflie number on this page was computed again after the fix,
> except the eye-sharpness plot, which on purpose counts only hits by the ball. The old ones are in
> [`results/before_settle/`](results/before_settle/).

### Fly circuit against a textbook rule

Strip the neuron names and the circuit says "fire when the object grows fast and does not drift
sideways". Engineers know that rule without any fly: **time to contact** `τ = θ / (dθ/dt)`
(Lee 1976) plus **constant bearing, decreasing range**. `circuits/ttc_baseline.py` implements it
with 6 parameters instead of 10.

The main result measures sideways drift without any noise, which makes near misses too easy. So
the comparison adds noise, or real pixels, and asks a fairer question: **at the same collision
rate, who raises fewer false alarms?** Everyone uses the same escape, and NSGA-II draws the whole
trade-off for each detector (5 seeds, 1000 throws per candidate, `scripts/fronts.py`).

![False alarms against collisions for each detector](results/fronts/fronts.png)

Collisions / false alarms on held-out throws, median of 5 seeds, parameters chosen on training
throws for at most 5% collisions:

| Detector | Geometry + noise | Eye, 1500 pixels | Eye, 6000 pixels |
|---|---|---|---|
| Fly circuit (LPLC2 + LC4) | 5.8% / 45% | 4.7% / 100% | 6.4% / 58% |
| Fly circuit without LC4 | 6.4% / 67% | 3.4% / 100% | 6.4% / 55% |
| Fly circuit without opponency | 1.9% / 100% | 3.5% / 100% | 3.9% / 100% |
| **Engineering rule** | 4.2% / **8%** | 4.8% / 99% | 6.6% / **40%** |

- **The rule wins** with noisy geometry and with the sharp eye.
- **Opponency is essential** in every setting where anyone does well.
- **LC4, the speed channel, helps with noisy geometry**; with the eye there is no clear difference.

**Why does the rule win?** It smooths its input and the fly circuit does not. Three more
variants, same budget and seeds, test that:

| Detector | Geometry + noise | Eye, 6000 pixels |
|---|---|---|
| Engineering rule | 4.2% / 8% | 6.6% / **40%** |
| Engineering rule **without** its filter | 5.8% / 91% | 6.7% / 39% |
| Fly circuit **with** a filter | 5.4% / 10% (one seed: 61%) | 5.8% / 65% |
| Fly circuit with a filter, drift also inhibits LC4 | 5.3% / **6%** | 6.4% / 58% |

- **With noisy geometry the filter explains the result.** Without it the rule collapses; with it
  the fly circuit almost catches up, and once drift inhibits LC4 too it is level with the rule in
  all 5 seeds.
- **With the eye it does not.** The filter changes nothing for either, and the rule stays ahead.
  I do not know yet why; one possibility is that 12 parameters are harder to evolve than 6.
- Both additions are engineering choices. Neurons do integrate over time, but these numbers were
  not measured in LPLC2 or LC4.

With ideal measurements and the weighted cost (3 seeds, the same 32,400 throws each,
`scripts/study.py`) luck decides more than the detector:

| Detector | Cost ↓, median (min to max) | Seeds that escape from everything |
|---|---|---|
| Fly circuit (LPLC2 + LC4) | 4.35 (2.43 to 4.73) | 2 of 3 |
| Fly circuit without LC4 | **1.03** (0.98 to 1.31) | 0 of 3 |
| Fly circuit without opponency | 4.39 (4.38 to 6.30) | 3 of 3 |
| Engineering rule | 4.06 (1.03 to 4.21) | 1 of 3 |

"Escape from everything" costs only about 4 points, so evolution often settles there. That is why
the comparison above uses false alarms at equal collisions instead of one weighted number.

### Seeing with pixels: how sharp must the eye be?

![What the eye sees during a threat and during a near miss](results/eye_demo.gif)

*A 6000-pixel eye in flight. Top: a threat; the giant fiber crosses its threshold and the drone
escapes. Bottom: a near miss it ignores. The two throws were picked to show both outcomes; this
circuit still escapes from 6 in 10 near misses.*

`src/flydrone/vision.py` replaces the exact geometry by a compound eye with photon noise and a
textured background; size, expansion, drift and bearing are all computed from the image. With
1500 pixels (~5° apart, like a fruit fly) **every detector ends up escaping from everything**.
`scripts/eye_resolution.py` shows why:

![Time the drone needs against time the eye gives](results/eye_resolution/eye_resolution.png)

- **Bottom:** with a gentle escape (3.8 m/s²) the drone must react about 0.55 s before impact.
- **Top:** at 0.6 s the ball covers about one pixel of a fly-sized eye, whose drift signal
  separates threats from near misses poorly (AUC 0.76). With 6000 pixels (2.6° apart) it reaches
  0.93, and 12,000 add nothing more.

A fly can afford blurry eyes because it takes off within milliseconds. Copying the circuit is not
enough: the eye has to match the body.

### Whole missions

![A mission seen from above](results/mission/mission.gif)

A second fly circuit, the compass steering of the central complex (EPG → PFL3,
`circuits/heading.py`), holds a course while balls keep coming, about 70% of them aimed at the
drone (`scripts/mission.py`, missions of one minute). The detectors are the 5% choices above,
evolved on a hovering drone and used unchanged.

Median of 5 evolved detectors, 500 missions each (range of survival):

| Reflex | Missions survived | Balls per hit | Escapes per ball | Progress, survivors (max 48 m) |
|---|---|---|---|---|
| None | 0% | 1.4 | 0% | none survived |
| Fly circuit | 71% (67% to 73%) | 30 | 82% | 16 m |
| **Fly circuit with filter, drift also inhibits LC4** | **84%** (83% to 85%) | 58 | 72% | 21 m |
| Engineering rule | 68% (65% to 72%) | 26 | 74% | 20 m |

**This is not a win for the fly.** In the 300 missions per detector I checked in detail, no loss
came from a ball the reflex missed: it always fired, often just too late. The rule was tuned to
the limit for a hovering drone and a moving one needs a little more time. Fire 10% earlier and
the rule survives **88%**; the fly circuit, also adjusted, reaches the same 88%
(`scripts/mission_margin.py`, [table](results/mission/margin.md)). What the fly circuit showed is
a more forgiving tuning, not a better detector. The missions use noisy geometry, not the pixel
eye.

### Wind and payload

The same 1000 throws of the main result, without and with a steady wind push of 0–2 m/s² and a
payload of −10% to +30% that the controllers are not told about (`scripts/robustness.py`):

| Controller | Collisions: calm → disturbed | False alarms: calm → disturbed | Crashes: calm → disturbed |
|---|---|---|---|
| Hand-tuned circuit | 74.9% → 54.7% | 96.8% → 98.1% | 59.1% → 33.2% |
| Evolved in the toy sim | 49.9% → 37.0% | 0.9% → 1.3% | 34.1% → 24.9% |
| **Evolved on the Crazyflie (calm)** | 0.0% → 2.6% | 4.7% → 5.1% | 0.0% → 0.0% |
| Evolved on the Crazyflie with disturbances | 0.0% → 1.0% | 100.0% → 100.0% | 0.0% → 0.0% |

The main circuit copes well. Training with disturbances (one seed) ended in "escape from
everything", so it did not help. Violent escapes crash less often in wind; I have not
investigated why.

### Safety against effort (NSGA-II)

![Pareto front on the Crazyflie](results/pybullet/pareto.png)

`scripts/pareto.py` (30 generations × 24 individuals) returns the whole trade-off between
collisions and control effort. The point that was safest in training still collides with 7.9% of
held-out threats (9.1% false alarms, effort 14.4); CMA-ES, with a larger budget, reaches 0% at
effort 20.

### Ablations in the toy simulator

Same budget for each variant (60 generations × 40 throws), 3 seeds, mean ± std
(`scripts/ablations.py`):

| Variant | Collisions (threats) | False alarms (near misses) | Cost ↓ |
|---|---|---|---|
| Full circuit (LPLC2 + LC4 + opponency) | 1.2% ± 0.6% | 33.8% ± 46.8% | 4.87 ± 1.73 |
| No radial-motion opponency | 1.7% ± 1.0% | 100.0% ± 0.0% | 8.27 ± 1.14 |
| LPLC2 only (size, with opponency) | 3.1% ± 1.4% | 0.0% ± 0.0% | 4.34 ± 0.29 |
| LC4 only (expansion speed) | 2.4% ± 1.2% | 100.0% ± 0.0% | 8.28 ± 0.74 |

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
| Vision | Exact geometry (main results), or a [pixel compound eye](#seeing-with-pixels-how-sharp-must-the-eye-be) with fly-like spacing and OFF signals; no real optics or T4/T5 motion detectors |
| Is the fly needed? | Compared with an engineering time-to-contact rule [above](#fly-circuit-against-a-textbook-rule) |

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
python scripts/study.py --sim toy-noisy  # fly circuit versus engineering rule
```

On the PyBullet Crazyflie (after installing gym-pybullet-drones, see
[docs/SETUP_WINDOWS.md](docs/SETUP_WINDOWS.md)):

```bash
python scripts/evolve.py --sim pybullet --generations 80 --out results/pybullet \
    --transfer-params results/best_params.json
python scripts/render_pybullet_gif.py    # results/pybullet_demo.gif (CPU renderer)
python scripts/fronts.py                 # false alarms against collisions, all detectors (hours)
python scripts/mission.py                # one-minute missions with the compass circuit
python scripts/fronts.py                 # false alarms against collisions, all detectors (hours)
python scripts/mission.py                # one-minute missions with the compass circuit
python scripts/fronts.py                 # false alarms against collisions, all detectors (hours)
python scripts/mission.py                # one-minute missions with the compass circuit
python scripts/fronts.py                 # false alarms against collisions, all detectors (hours)
python scripts/mission.py                # one-minute missions with the compass circuit
```

The toy-sim demo (top-down view) is in [results/toy_demo.gif](results/toy_demo.gif).

## Repository layout

```
src/flydrone/
  sensing.py            simulated looming features (θ, dθ/dt, drift)
  vision.py             the same features computed from the pixels of a compound eye
  circuits/looming.py   LPLC2 + LC4 -> Giant Fiber escape circuit
  circuits/ttc_baseline.py  engineering rule: time to contact + bearing rate
  circuits/heading.py   EPG -> PFL3 goal-directed steering (central complex)
  sim/toy.py            fast point-mass simulator used for tests and prototyping
  sim/pybullet_env.py   Crazyflie 2.x in gym-pybullet-drones, same interface
  sim/mission.py        whole missions: hold a course and dodge ball after ball
  replay.py             score detectors on recorded signals (thousands of times faster)
  sim/mission.py        whole missions: hold a course and dodge ball after ball
  replay.py             score detectors on recorded signals (thousands of times faster)
  sim/mission.py        whole missions: hold a course and dodge ball after ball
  replay.py             score detectors on recorded signals (thousands of times faster)
  sim/mission.py        whole missions: hold a course and dodge ball after ball
  replay.py             score detectors on recorded signals (thousands of times faster)
  fitness.py            cost function shared by all optimisers
  evolution.py          CMA-ES loop, held-out tests, fixed-parameter ablations
  protocol.py           stricter protocol: restarts, validation set, wide ranges
scripts/                evolve.py, study.py, fronts.py, mission.py, eye_resolution.py, ablations.py,
                        pareto.py, robustness.py, render_*_gif.py, fetch_connectome.py
tests/                  pytest suite (run in CI on every push)
docs/PLAN.md            4-weekend roadmap
```

## Limitations

- PyBullet: rigid-body Crazyflie with motor thrust/torque and attitude dynamics, but no
  aerodynamic drag or downwash enabled; the toy sim is a point mass with actuator lag.
- Thrown objects fly straight at constant speed and are not physics bodies; a hit is
  detected geometrically (sphere of radius 10 cm around the drone).
- The main result uses ideal geometry: noise on the angular size only, none on the drift. The
  comparison with the engineering rule adds noise or real pixels.
- Evolution is not reliable: three main runs ended at 5%, 24% and 62% false alarms.
- The pixel eye sees one dark ball in front of a distant background: no other moving objects,
  bright objects or parallax. Tilting during the escape makes the background itself look like
  motion, which does not matter here only because the reflex fires once.
- One escape per throw in training; in the missions the reflex is ready again after each ball.

## Roadmap

See [docs/PLAN.md](docs/PLAN.md). Done: toy sim, CMA-ES, port to gym-pybullet-drones, pixel vision,
NSGA-II, ablations, wind and payload, fly against rule, missions with the compass circuit. Next:
connectome-derived weight priors (needs a free neuPrint token), and finding out why the rule
stays ahead with the pixel eye.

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
