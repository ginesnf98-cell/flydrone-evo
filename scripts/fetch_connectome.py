"""Fetch synapse counts for the looming-escape pathway from neuPrint.

The counts (LPLC2 -> GF and LC4 -> GF) give a connectome-based prior for the
relative weights w_size : w_speed in the circuit model.

Setup:
    pip install -e ".[connectome]"
    # Create a free account at https://neuprint.janelia.org, copy your token, then:
    export NEUPRINT_APPLICATION_CREDENTIALS="<your token>"   # never commit it

Usage:
    # 1) Find the exact cell-type names used in the dataset (they differ between datasets):
    python scripts/fetch_connectome.py --search "LPLC2|LC4|Giant.*|DNp01"
    # 2) Fetch the connections:
    python scripts/fetch_connectome.py --pre LPLC2 LC4 --post "Giant Fiber"

Licence: hemibrain data is CC BY 4.0 (cite Scheffer et al. 2020, eLife 9:e57443).
Check the licence of any other dataset you select with --dataset before publishing.
"""

from __future__ import annotations

import argparse
from pathlib import Path

from neuprint import Client, fetch_neurons, fetch_simple_connections
from neuprint import NeuronCriteria as NC

SERVER = "neuprint.janelia.org"


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dataset", default="hemibrain:v1.2.1")
    ap.add_argument("--search", help="regex: list cell types matching it and exit")
    ap.add_argument("--pre", nargs="+", default=["LPLC2", "LC4"])
    ap.add_argument("--post", default="Giant Fiber")
    ap.add_argument("--out", type=Path, default=Path("data/connectome/looming_weights.csv"))
    args = ap.parse_args()

    client = Client(SERVER, dataset=args.dataset)  # token read from env var

    if args.search:
        neurons, _ = fetch_neurons(NC(type=args.search, regex=True), client=client)
        print(neurons.groupby("type").size().rename("n_neurons").to_string())
        return

    rows = []
    for pre in args.pre:
        conn = fetch_simple_connections(NC(type=pre), NC(type=args.post), client=client)
        rows.append(
            {
                "pre_type": pre,
                "post_type": args.post,
                "n_pre_neurons": conn["bodyId_pre"].nunique() if len(conn) else 0,
                "total_synapses": int(conn["weight"].sum()) if len(conn) else 0,
                "dataset": args.dataset,
            }
        )

    import pandas as pd

    df = pd.DataFrame(rows)
    total = df["total_synapses"].sum()
    df["relative_weight"] = df["total_synapses"] / total if total else 0.0
    args.out.parent.mkdir(parents=True, exist_ok=True)
    df.to_csv(args.out, index=False)
    print(df.to_string(index=False))
    if total == 0:
        print("\nNo synapses found: check the type names with --search.")
    print(f"\nSaved to {args.out}")


if __name__ == "__main__":
    main()
