#!/usr/bin/env python3
"""
Compute per-cell Shannon entropy of a saved occupancy-grid map (.yaml + .pgm).

Each cell holds an occupancy probability p, and its binary entropy is

    H(p) = -(p log2 p + (1 - p) log2 (1 - p))      [bits]

The map entropy is the sum over cells (the cell-wise form of the map entropy
used for exploration by Stachniss et al., 2005), and the mean per cell makes
maps of different size comparable. Lower means a more certain map.

Usage:
    python map_entropy.py path/to/map.yaml [--save entropy.png] [--show] [--legacy]

Default method
    p = (255 - pixel) / 255 (map_server convention, negate: 0), and pixels with
    value 205 (the unknown value written by map_saver in trinary mode) get p = 0.5.
    All cells are counted, unknown and free included.

--legacy
    The method used for the numbers in the lab reports: p = pixel / 255, a
    trial-and-error "unknown" mask, and free cells (pixel >= 254) left out.
    Kept so the report figures can be reproduced. See docs/entropy.md.
"""
import argparse
from pathlib import Path

import numpy as np
import yaml
from PIL import Image

UNKNOWN_PIXEL = 205  # map_saver, trinary mode
EPS = 1e-7           # avoids log(0)


def load_map_metadata(yaml_path):
    with open(yaml_path, "r") as f:
        return yaml.safe_load(f)


def load_pgm(pgm_path):
    return np.array(Image.open(pgm_path).convert("L"))


def binary_entropy(p):
    """Compute binary Shannon entropy in bits, element-wise."""
    p = np.clip(p, EPS, 1.0 - EPS)
    return -(p * np.log2(p) + (1.0 - p) * np.log2(1.0 - p))


def occupancy_probabilities(img, negate=False):
    """Convert pixel values to occupancy probabilities P(occupied)."""
    p = img.astype(np.float64) / 255.0
    if not negate:
        p = 1.0 - p
    unknown = img == UNKNOWN_PIXEL
    p[unknown] = 0.5
    return p, unknown


def legacy_entropy(img):
    """Compute entropy using the legacy method from the lab reports."""
    p = img.astype(np.float32) / 255.0
    p[(img > 250) & (img < 255)] = 0.5
    return binary_entropy(p), img < 254


def summarize(entropy_map, mask, unknown_mask=None):
    sel = entropy_map[mask]
    out = {
        "cells_counted": int(mask.sum()),
        "total_bits": float(sel.sum()),
        "mean_bits_per_cell": float(sel.mean()) if sel.size else 0.0,
    }
    if unknown_mask is not None:
        out["unknown_cells"] = int(unknown_mask.sum())
        out["unknown_bits"] = float(entropy_map[unknown_mask].sum())
    return out


def map_entropy(yaml_path, legacy=False):
    yaml_path = Path(yaml_path)
    meta = load_map_metadata(yaml_path)
    # The image path in the yaml is relative to the yaml file, not to the cwd.
    img = load_pgm(yaml_path.parent / meta["image"])

    if legacy:
        h, mask = legacy_entropy(img)
        return summarize(h, mask), h
    p, unknown = occupancy_probabilities(img, negate=bool(meta.get("negate", 0)))
    h = binary_entropy(p)
    return summarize(h, np.ones_like(unknown, dtype=bool), unknown), h


def plot_entropy(h, title, save=None, show=False):
    import matplotlib
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.figure()
    plt.imshow(h, cmap="inferno")
    plt.colorbar(label="Entropy [bits]")
    plt.xlabel("x-coordinate [cells]")
    plt.ylabel("y-coordinate [cells]")
    plt.title(title)
    if save:
        plt.savefig(save, dpi=150, bbox_inches="tight")
    if show:
        plt.show()
    plt.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    ap.add_argument("yaml", help="map .yaml file (the .pgm must be where it points)")
    ap.add_argument("--legacy", action="store_true", help="method used in the lab reports")
    ap.add_argument("--save", help="save the entropy heat map to this PNG")
    ap.add_argument("--show", action="store_true", help="open the heat map window")
    args = ap.parse_args()

    stats, h = map_entropy(args.yaml, legacy=args.legacy)
    print(f"Method               : {'legacy (lab reports)' if args.legacy else 'default'}")
    print(f"Cells counted        : {stats['cells_counted']}")
    print(f"Total map entropy    : {stats['total_bits']:.2f} bits")
    print(f"Mean entropy per cell: {stats['mean_bits_per_cell']:.4f} bits")
    if "unknown_cells" in stats:
        print(f"Unknown cells        : {stats['unknown_cells']} ({stats['unknown_bits']:.2f} bits)")
    if args.save or args.show:
        plot_entropy(h, "Map entropy (per cell)", args.save, args.show)


if __name__ == "__main__":
    main()
