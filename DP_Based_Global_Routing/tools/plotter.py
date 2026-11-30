#!/usr/bin/env python3
"""Plot per-layer edge utilization from an ISPD benchmark and routing result."""

import argparse
import math
from pathlib import Path
import re

import matplotlib
import matplotlib.pyplot as plt
import numpy as np

from verifier import parse_benchmark_text


SEGMENT = re.compile(r"\((\d+),(\d+),(\d+)\)-\((\d+),(\d+),(\d+)\)")


def load_utilization(design, route):
    bench = parse_benchmark_text(Path(design).read_text(), str(design))
    hshape = (bench.layers, bench.gridy, bench.gridx - 1)
    vshape = (bench.layers, bench.gridy - 1, bench.gridx)
    hdemand = np.zeros(hshape, dtype=float)
    vdemand = np.zeros(vshape, dtype=float)
    hcapacity = np.broadcast_to(np.array(bench.hcap)[:, None, None], hshape).copy()
    vcapacity = np.broadcast_to(np.array(bench.vcap)[:, None, None], vshape).copy()
    for (x, y, layer), capacity in bench.hcap_override.items():
        hcapacity[layer, y, x] = capacity
    for (x, y, layer), capacity in bench.vcap_override.items():
        vcapacity[layer, y, x] = capacity

    net = None
    with Path(route).open() as stream:
        for raw in stream:
            line = raw.strip()
            if not line:
                continue
            if line == "!":
                net = None
                continue
            if not line.startswith("("):
                net = bench.nets[bench.net_index_by_name[line.split()[0]]]
                continue
            match = SEGMENT.fullmatch(line)
            if match is None or net is None:
                raise ValueError(f"Invalid route line: {line}")
            x1, y1, l1, x2, y2, l2 = map(int, match.groups())
            x1, y1 = bench.xytogrid(x1, y1)
            x2, y2 = bench.xytogrid(x2, y2)
            layer = l1 - 1
            if not (1 <= l1 <= bench.layers and 1 <= l2 <= bench.layers
                    and 0 <= x1 < bench.gridx and 0 <= x2 < bench.gridx
                    and 0 <= y1 < bench.gridy and 0 <= y2 < bench.gridy):
                raise ValueError(f"Route segment outside the grid: {line}")
            if sum((x1 != x2, y1 != y2, l1 != l2)) != 1:
                raise ValueError(f"Route segment must follow one axis: {line}")
            demand = max(net.min_width, bench.minw[layer]) + bench.mins[layer]
            if x1 != x2:
                hdemand[layer, y1, min(x1, x2):max(x1, x2)] += demand
            elif y1 != y2:
                vdemand[layer, min(y1, y2):max(y1, y2), x1] += demand
            # Vias do not consume horizontal or vertical edge capacity.

    def utilization(demand, capacity):
        ratio = np.zeros_like(demand)
        np.divide(demand, capacity, out=ratio, where=capacity > 0)
        ratio[(capacity <= 0) & (demand > 0)] = np.inf
        return ratio

    horizontal = utilization(hdemand, hcapacity)
    vertical = utilization(vdemand, vcapacity)
    cells = np.zeros((bench.layers, bench.gridy, bench.gridx))
    cells[:, :, :-1] = np.maximum(cells[:, :, :-1], horizontal)
    cells[:, :, 1:] = np.maximum(cells[:, :, 1:], horizontal)
    cells[:, :-1, :] = np.maximum(cells[:, :-1, :], vertical)
    cells[:, 1:, :] = np.maximum(cells[:, 1:, :], vertical)
    return cells


def draw(design, route, image):
    layers = load_utilization(design, route)
    panels = [("Maximum across layers", layers.max(axis=0))]
    panels.extend((f"Layer {i + 1}", layer) for i, layer in enumerate(layers))
    columns = min(3, len(panels))
    rows = math.ceil(len(panels) / columns)
    fig, axes = plt.subplots(rows, columns, figsize=(5 * columns, 4.5 * rows),
                             squeeze=False, layout="constrained")
    for ax, (title, values) in zip(axes.flat, panels):
        chart = ax.imshow(np.minimum(values, 2), origin="lower", interpolation="nearest",
                          cmap="turbo", vmin=0, vmax=2)
        ax.set_title(title)
        ax.set_xlabel("Grid X")
        ax.set_ylabel("Grid Y")
    for ax in list(axes.flat)[len(panels):]:
        ax.set_visible(False)
    bar = fig.colorbar(chart, ax=list(axes.flat)[:len(panels)], shrink=0.85)
    bar.set_label("Edge utilization (demand / capacity)")
    bar.set_ticks([0, 0.5, 1, 1.5, 2], labels=["0", "0.5", "1", "1.5", "≥2"])
    fig.suptitle(f"{Path(design).stem} — Routing congestion\n"
                 "Each cell shows the highest utilization of its adjacent edges.")
    Path(image).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(image, dpi=180)
    print(f"Saved routing diagram to {image}")
    if matplotlib.get_backend().lower() != "agg":
        plt.show()
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("design", type=Path)
    parser.add_argument("route", type=Path)
    parser.add_argument("--image", type=Path, required=True)
    args = parser.parse_args()
    draw(args.design, args.route, args.image)
