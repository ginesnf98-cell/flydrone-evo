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
Weekends 2-3 are done, plus the time-to-contact baseline and pixel vision. Do not claim that the
fly circuit beats the engineering rule: under the stricter protocol (`protocol.py`) it does not
so far. The plain sims measure drift without noise; prefer `pybullet-noisy` or
`pybullet-eye6000` for comparisons. With the fly-sized eye (`pybullet-eye`) everything escapes
from everything, because the drone needs ~0.55 s (see `results/eye_resolution/`).
Open: finish `scripts/study.py` on several seeds and update README and report; connectome prior
(needs a free neuPrint token from the owner); heading circuit (optional).
Long PyBullet runs: log to ~/logs, run them from a clone, and keep the laptop open and plugged in
(with the lid closed it suspended and lost 7 h on 2026-12-29).
