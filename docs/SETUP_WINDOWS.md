# Setup on Windows 10 (no CUDA GPU) with WSL2

All commands run inside the **Ubuntu (WSL2)** terminal, not PowerShell.

## 1. Project and Python environment

The repo lives in `C:\Users\<you>\Documents\flydrone-evo`, which WSL sees as
`/mnt/c/Users/<you>/Documents/flydrone-evo`. Working from there is fine; it is a bit slower
than the Linux filesystem, which only matters for big simulations.

```bash
sudo apt update && sudo apt install -y python3-venv python3-dev build-essential git ffmpeg
cd /mnt/c/Users/<you>/Documents/flydrone-evo
python3 -m venv .venv && source .venv/bin/activate
pip install --upgrade pip
pip install -e ".[dev,evo,viz]"
pytest
```

> If the `.venv` inside a Windows folder gives permission problems, create it in Linux
> instead: `python3 -m venv ~/venvs/flydrone && source ~/venvs/flydrone/bin/activate`.

## 2. gym-pybullet-drones (weekend 2)

PyBullet has no prebuilt wheels beyond Python 3.10, so it compiles from source: that is why
`build-essential` is installed above. Ubuntu 22.04 ships Python 3.10.

```bash
cd ~ && git clone https://github.com/learnsyslab/gym-pybullet-drones.git
cd gym-pybullet-drones && pip install -e .
cd gym_pybullet_drones/examples && python3 pid.py --gui False
```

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
