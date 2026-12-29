# Roadmap (4 weekends)

Goal: a recruiter understands the project in 2 minutes (GIF, results table, tests).

## Weekend 1 — Foundations ✅ done

- [x] Repo skeleton, MIT licence, CI (ruff + pytest + evolution smoke test)
- [x] Looming circuit (LPLC2 + LC4 → GF) with radial-motion opponency
- [x] Point-mass toy simulator, fitness function, CMA-ES script, held-out table, GIF
- [x] Install gym-pybullet-drones in WSL2 (see `SETUP_WINDOWS.md`) and run its PID example
- [x] Measure: ~5x real time for one drone at 240 Hz (~1.5 h for 10,000 ten-second episodes on 4 workers)

## Weekend 2 — Move to gym-pybullet-drones ✅ done

- [x] `src/flydrone/sim/pybullet_env.py`: hovering Crazyflie + a sphere thrown at it
- [x] Use the built-in PID as the "hover controller"; the circuit overrides the target
      position during an escape (sideways + up)
- [x] Same `EpisodeResult` / `fitness.py` interface as the toy sim, so `evolve.py` works unchanged
- [x] Record the demo with `getCameraImage` (CPU renderer) → `results/pybullet_demo.gif`

## Weekend 3 — Evolution for real ✅ mostly done

- [x] CMA-ES on the PyBullet version: 80 gen × 40 throws, ~65 min → 0% collisions, 9.5% false alarms
- [x] NSGA-II with pymoo: Pareto front of collision rate vs control effort (`scripts/pareto.py`)
- [x] Domain randomisation: object size/speed/direction, sensor noise, payload mass, steady wind (`--disturbances`, `scripts/robustness.py`)
- [~] Ablations: no opponency; LPLC2 only; LC4 only done (`scripts/ablations.py`); connectome-ratio weights need the neuPrint token
- [x] Repeatability: second evolution seed and warm start from the toy-evolved parameters
- [x] Engineering baseline and pixel vision (`vision.py`, `scripts/eye_resolution.py`)
- [~] Stricter fly-versus-rule study, several seeds (`scripts/study.py`: `pybullet-noisy`, `pybullet-eye6000`)
- [ ] `scripts/fetch_connectome.py` → use LPLC2:LC4 synapse ratio as a prior; compare

## Weekend 4 — Polish (and optional extras)

- [ ] README: PyBullet GIF on top, final table, Pareto plot, 3-command quickstart
- [ ] Optional: EPG → PFL3 heading circuit (`circuits/heading.py`) flying to a goal
      direction while keeping the escape reflex
- [ ] Optional: short write-up / blog post; pin the repo on GitHub

## If time runs out, cut in this order

1. Heading circuit  2. NSGA-II (keep CMA-ES)  3. Connectome prior  4. Wind randomisation

## Optional later: real drone

Crazyflie 2.1+ with Flow deck v2 (same platform that gym-pybullet-drones models).
Start with the reflex triggered by a distance sensor before trying a camera.
