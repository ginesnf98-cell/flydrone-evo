# Notes for Claude Code

Portfolio project: fruit-fly-inspired looming-escape reflex for a quadrotor (LPLC2 + LC4 →
Giant Fiber), parameters tuned with CMA-ES. Owner studies Electronic & Automation
Engineering; replies to him in Spanish, code/comments/docs in English.

## Machine
Windows, no CUDA GPU, 4 cores, 8 GB RAM. Work inside WSL2 Ubuntu (user `gines`).
Venv: `source ~/venvs/flydrone/bin/activate` (Python 3.12 via uv, CPU-only torch).
gym-pybullet-drones is cloned in `~/gym-pybullet-drones` and installed editable;
it requires Python 3.12+. PID example runs ~5x real time for one drone (headless).
Heavy jobs can go to Google Colab. Never suggest Isaac Lab or anything needing an RTX GPU.

## Commands
- `pip install -e ".[dev,evo,viz]"`
- `pytest` and `ruff check .` must pass before every commit (CI runs both).
- `python scripts/evolve.py --workers 4` → `results/summary.md`, `best_params.json`
- `python scripts/render_toy_gif.py` → `results/toy_demo.gif`

## Conventions
- Every simulator returns `flydrone.sim.toy.EpisodeResult` so `fitness.py` and
  `evolve.py` work unchanged across simulators.
- Optimisers see parameters in the unit cube (`to_unit_vector` / `from_unit_vector`).
- Be explicit about what is biological vs engineered (README table). Say
  "connectome-informed", never "fly brain flies a drone".
- Connectome data keeps its licence (hemibrain CC BY 4.0, FlyWire CC BY-NC 4.0); only
  small derived CSVs go in git. Never commit tokens (`NEUPRINT_APPLICATION_CREDENTIALS`).

## Next task
All four weekends are done except the connectome prior (needs a free neuPrint token from the owner).
What the results say, so nobody claims more:
- The fly circuit does not beat the engineering rule. With noisy geometry a filter plus drift
  inhibition of LC4 makes them level; with the 6000-pixel eye the rule stays ahead and the reason
  is unknown (`results/fronts/`).
- Compare detectors by false alarms at equal collisions (`scripts/fronts.py`), not by the weighted
  cost: "escape from everything" costs only ~4 points.
- In missions the filtered fly circuit survives more (84% vs 68%) only until the rule fires 10%
  earlier; then both reach 88% (`results/mission/margin.md`).
- Episodes must keep flying after the throw (`SETTLE_S`), or evolution hides crashes.
  `results/before_settle/` is outdated: never quote it.
Long PyBullet runs: log to ~/logs, run them from a clone, and keep the laptop open and plugged in
(with the lid closed it suspended and lost 7 h on 2026-12-29).
