#!/usr/bin/env python3
"""Create top and side previews from an STL vertex cloud."""

import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from stl_bounds import vertices


def main() -> int:
    source = Path(sys.argv[1])
    target = Path(sys.argv[2])
    sampled = list(vertices(source))[::60]
    x = [p[0] / 1000.0 for p in sampled]
    y = [p[1] / 1000.0 for p in sampled]
    z = [p[2] / 1000.0 for p in sampled]

    fig, axes = plt.subplots(2, 1, figsize=(14, 6), constrained_layout=True)
    axes[0].scatter(x, y, s=0.4, c=z, cmap="viridis")
    axes[0].set_aspect("equal", adjustable="box")
    axes[0].set_title("Pipe environment - top view")
    axes[0].set_xlabel("X [m]")
    axes[0].set_ylabel("Y [m]")
    axes[0].grid(True, alpha=0.25)

    axes[1].scatter(x, z, s=0.4, c=y, cmap="coolwarm")
    axes[1].set_aspect("equal", adjustable="box")
    axes[1].set_title("Pipe environment - side view")
    axes[1].set_xlabel("X [m]")
    axes[1].set_ylabel("Z [m]")
    axes[1].grid(True, alpha=0.25)

    fig.savefig(target, dpi=160)
    print(target)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
