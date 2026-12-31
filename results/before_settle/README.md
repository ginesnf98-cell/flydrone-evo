Crazyflie results obtained **before** the simulator kept flying after the throw (`SETTLE_S` in
`sim/pybullet_env.py`). A drone that crashed right after dodging counted as safe, so these numbers
are optimistic. Kept only as a record; do not quote them.

- `pybullet`, `pybullet-noisy`, `pybullet-eye`, `pybullet-eye6000`: seed 0 of `scripts/study.py`
- `pybullet_ttc_seed*`: the first engineering baseline, narrow parameter ranges
- `pybullet_ablations`: one seed per variant, small budget
