# Notes for Claude Code

Portfolio project: fruit-fly-inspired looming-escape reflex for a quadrotor (LPLC2 + LC4 →
Giant Fiber), parameters tuned with CMA-ES. Owner studies Electronic & Automation
Engineering; replies to him in Spanish, code/comments/docs in English.

## Machine
Windows 10, no CUDA GPU, 4 cores, 8 GB RAM. Work inside WSL2 Ubuntu (Python 3.10).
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
Weekend 2 in `docs/PLAN.md`: `src/flydrone/sim/pybullet_env.py` using gym-pybullet-drones.
