# Connectome data

Small, derived tables only (a few rows of synapse counts). Bulk downloads go to
`data/raw/`, which is git-ignored.

| Dataset | Licence | Cite |
|---|---|---|
| hemibrain v1.2.1 (Janelia FlyEM, via neuPrint) | CC BY 4.0 | Scheffer et al. 2020, *eLife* 9:e57443 |
| FlyWire FAFB v783 (via Codex / Zenodo) | CC BY-NC 4.0 (non-commercial) | Dorkenwald et al. 2024, *Nature* 634:124; Schlegel et al. 2024, *Nature* 634:139 |

The code in this repository is MIT-licensed; that licence does **not** apply to
the data, which keeps its own licence. Regenerate the tables with
`scripts/fetch_connectome.py`.
