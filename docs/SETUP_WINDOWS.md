# Setup on Windows (no CUDA GPU) with WSL2

All commands run inside the **Ubuntu (WSL2)** terminal, not PowerShell.

## 1. Project and Python environment

The repo lives in `C:\Users\<you>\Documents\flydrone-evo`, which WSL sees as
`/mnt/c/Users/<you>/Documents/flydrone-evo`. Working from there is fine; it is a bit slower
than the Linux filesystem, which only matters for big simulations.

```bash
# System tools (once). uv installs the exact Python version, independent of Ubuntu's own.
sudo apt update && sudo apt install -y build-essential git pipx ffmpeg
pipx install uv && pipx ensurepath          # then open a new Ubuntu terminal

uv python install 3.12
uv venv --python 3.12 ~/venvs/flydrone      # venv on the Linux filesystem (faster)
source ~/venvs/flydrone/bin/activate
cd /mnt/c/Users/<you>/Documents/flydrone-evo
uv pip install -e ".[dev,evo,viz]"
pytest
```

## 2. gym-pybullet-drones (weekend 2)

gym-pybullet-drones 2.2 requires **Python 3.12+** and pulls in PyTorch. Install the CPU-only
PyTorch first, otherwise pip downloads several GB of CUDA libraries that this PC cannot use.
PyBullet compiles from source (that is why `build-essential` is installed): ~30-45 min once.

```bash
source ~/venvs/flydrone/bin/activate
uv pip install torch --index-url https://download.pytorch.org/whl/cpu
cd ~ && git clone https://github.com/learnsyslab/gym-pybullet-drones.git
cd gym-pybullet-drones && uv pip install -e .
python gym_pybullet_drones/examples/pid.py --num_drones 1 --gui False --plot False
```

Measured on this PC (4 cores, WSL2 with 3.8 GB RAM): the PID example runs at **~5x real time**
for one drone at 240 Hz (10 s of flight in 2 s), ~3.3x with three drones. So a 10 s episode
costs ~2 s of one core, and 10,000 episodes on 4 workers take ~1.5 h.

## 3. Push to GitHub (first time)

```bash
git config --global user.name "Your Name"
git config --global user.email "you@example.com"
cd /mnt/c/Users/<you>/Documents/flydrone-evo
git init -b main
git add .
git commit -m "Looming-escape circuit, toy simulator, CMA-ES, tests and CI"
```

Then create an **empty** public repo called `flydrone-evo` on github.com (no README, no
licence: they already exist here) and:

```bash
git remote add origin https://github.com/ginesnf98-cell/flydrone-evo.git
git push -u origin main
```

GitHub asks for a username and a **personal access token** (not your password). With the
GitHub CLI (`gh auth login`, then `gh repo create flydrone-evo --public --source=. --push`)
both steps happen at once.

The README CI badge already points to `ginesnf98-cell`; change it if you fork the repo.
