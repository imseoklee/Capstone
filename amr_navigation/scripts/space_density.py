#!/usr/bin/env python3
"""Space-efficiency analysis for AMR deep-stacking ("적치") storage.

The thesis: conventional AMR warehouses keep every pallet touching an aisle so a
single AMR can reach it. That single-deep rule wastes floor area. Deep stacking
(depth d ≥ 2) packs pallets behind one another, raising density — but a buried
pallet is now unreachable without DIGGING, which is exactly what the two-AMR
collaborative controller enables. This script quantifies the density side of that
trade-off; the time cost is measured separately in the simulation.

Model (per storage lane served by one working aisle of width ``w_a``):
    storage-area fraction      rho(d)  = d*p / (d*p + w_a)
    density gain vs single-deep G(d)   = rho(d) / rho(1) - 1
    floor area per pallet       A(d)   = W * (p + w_a/d)
    floor-area saving vs d=1            = 1 - A(d)/A(1) = 1 - (p + w_a/d)/(p + w_a)

where  p  = per-pallet depth pitch, W = lateral lane width, w_a = aisle width.

Default dimensions are derived from the real stage layout
(``occupancy_map/maps/Map01_prim_structure.txt``): the blocker(_01)/target(_02)
pair sits ~1.34 m apart in depth (a 2-deep stack), and pallet lines are ~2.1 m
apart laterally. The working-aisle width defaults to the planner's
``pre_dock_distance`` (2.5 m) and is tunable with ``--aisle``.

Outputs (no Isaac Sim needed):
  * a printed table + ``result/space_density.csv``
  * ``result/space_density.png``      — density gain & floor-area saving vs depth
  * ``result/space_layout.png``       — top-view: single-deep vs deep-stacked

Usage:
    python3 space_density.py                     # defaults from Map01
    python3 space_density.py --aisle 3.0 --dmax 5
"""

from __future__ import annotations

import argparse
import csv
import os
import re

import matplotlib
matplotlib.use("Agg")  # headless: write files, never open a window
import matplotlib.pyplot as plt
import matplotlib.patches as patches

_REPO_ROOT = os.path.dirname(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
)
_PRIM_FILE = os.path.join(
    _REPO_ROOT, "occupancy_map", "maps", "Map01_prim_structure.txt"
)
_RESULT_DIR = os.path.join(_REPO_ROOT, "result")

_PRIM_RE = re.compile(
    r"/Root/(?P<name>PalletBin_(?P<line>[A-Z])_(?P<slot>\d+))\s*\|\s*"
    r"position=\((?P<x>[-\d.]+),\s*(?P<y>[-\d.]+),\s*(?P<z>[-\d.]+)\)"
)


# --------------------------------------------------------------------------- #
# Dimension extraction from the real stage layout
# --------------------------------------------------------------------------- #
def derive_dimensions_from_stage(prim_file: str) -> dict:
    """Pull pallet depth pitch and lateral lane pitch from Map01 coordinates.

    Falls back to literature-typical values if the file is missing/unparseable,
    so the analysis still runs standalone.
    """
    pallets = {}
    try:
        with open(prim_file, "r", encoding="utf-8") as handle:
            for raw in handle:
                m = _PRIM_RE.search(raw)
                if not m:
                    continue
                pallets[m.group("name")] = {
                    "line": m.group("line"),
                    "slot": m.group("slot"),
                    "x": float(m.group("x")),
                    "y": float(m.group("y")),
                }
    except OSError:
        pass

    # depth pitch = |x(_02) - x(_01)| averaged over lines that have both slots
    depth_pitches = []
    lateral_y = {}
    for name, p in pallets.items():
        lateral_y.setdefault(p["line"], {})[p["slot"]] = p
    for line, slots in lateral_y.items():
        if "01" in slots and "02" in slots:
            depth_pitches.append(abs(slots["02"]["x"] - slots["01"]["x"]))

    # lateral pitch = median gap between consecutive blocker y's on one side
    blocker_y = sorted(
        p["y"] for p in pallets.values() if p["slot"] == "01" and p["x"] > 0
    )
    lat_gaps = [abs(b - a) for a, b in zip(blocker_y, blocker_y[1:]) if abs(b - a) > 0.1]

    p_depth = round(sum(depth_pitches) / len(depth_pitches), 3) if depth_pitches else 1.344
    w_lane = round(sorted(lat_gaps)[len(lat_gaps) // 2], 3) if lat_gaps else 2.1
    return {
        "pallet_depth_m": p_depth,
        "lane_width_m": w_lane,
        "n_pallets": len(pallets),
        "source": prim_file if pallets else "(defaults; stage file not read)",
        "pallets": pallets,
    }


# --------------------------------------------------------------------------- #
# Density model
# --------------------------------------------------------------------------- #
def density_table(p: float, w_a: float, lane_w: float, d_max: int) -> list[dict]:
    rho1 = p / (p + w_a)
    area1 = lane_w * (p + w_a)  # floor area per pallet at single-deep
    rows = []
    for d in range(1, d_max + 1):
        rho = (d * p) / (d * p + w_a)
        area = lane_w * (p + w_a / d)
        rows.append({
            "depth_d": d,
            "storage_fraction_rho": round(rho, 4),
            "density_gain_pct": round((rho / rho1 - 1.0) * 100.0, 1),
            "floor_area_per_pallet_m2": round(area, 3),
            "floor_area_saving_pct": round((1.0 - area / area1) * 100.0, 1),
        })
    return rows


def write_csv(rows: list[dict], path: str) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def print_table(rows: list[dict], dims: dict, w_a: float) -> None:
    print("Dimensions (from %s):" % dims["source"])
    print("  pallet depth pitch p = %.3f m, lateral lane width W = %.3f m, "
          "aisle w_a = %.2f m, pallets in stage = %d"
          % (dims["pallet_depth_m"], dims["lane_width_m"], w_a, dims["n_pallets"]))
    print()
    hdr = ("depth d", "rho(d)", "density gain", "area/pallet", "area saving")
    print("  %-8s %-9s %-13s %-13s %-12s" % hdr)
    print("  " + "-" * 58)
    for r in rows:
        print("  %-8d %-9.4f %-13s %-13s %-12s" % (
            r["depth_d"], r["storage_fraction_rho"],
            f"{r['density_gain_pct']:+.1f}%",
            f"{r['floor_area_per_pallet_m2']:.3f} m2",
            f"{r['floor_area_saving_pct']:+.1f}%",
        ))
    print()


# --------------------------------------------------------------------------- #
# Plots
# --------------------------------------------------------------------------- #
def plot_density(rows: list[dict], path: str) -> None:
    depths = [r["depth_d"] for r in rows]
    gain = [r["density_gain_pct"] for r in rows]
    saving = [r["floor_area_saving_pct"] for r in rows]

    fig, ax = plt.subplots(figsize=(7, 4.5))
    width = 0.38
    x = range(len(depths))
    ax.bar([i - width / 2 for i in x], gain, width,
           label="Density gain vs single-deep", color="#3b7dd8")
    ax.bar([i + width / 2 for i in x], saving, width,
           label="Floor-area saving / pallet", color="#e08a3c")
    ax.set_xticks(list(x))
    ax.set_xticklabels([f"d={d}" for d in depths])
    ax.set_ylabel("Improvement (%)")
    ax.set_title("Storage-density benefit of deep stacking")
    ax.axhline(0, color="black", linewidth=0.6)
    ax.legend()
    for i, (g, s) in enumerate(zip(gain, saving)):
        ax.text(i - width / 2, g + 0.6, f"{g:+.0f}%", ha="center", fontsize=8)
        ax.text(i + width / 2, s + 0.6, f"{s:+.0f}%", ha="center", fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def _draw_lane(ax, x0, y0, depth, width, color, label=None):
    ax.add_patch(patches.Rectangle((x0, y0), depth, width,
                 facecolor=color, edgecolor="black", linewidth=0.8))
    if label:
        ax.text(x0 + depth / 2, y0 + width / 2, label,
                ha="center", va="center", fontsize=7)


def plot_layout(dims: dict, p: float, w_a: float, lane_w: float, path: str) -> None:
    """Top-view of the depth footprint to store the SAME 2 pallets each way.

    Consistent with the single-sided model A(d)=W*(p+w_a/d): a single-deep layout
    must give every pallet its own aisle face (depth = 2p + 2*w_a for 2 pallets),
    whereas a 2-deep stack lets both pallets share one aisle (depth = 2p + w_a).
    The shaded grey bands are aisle (non-storage) floor — the wasted area.
    """
    n_lines = 3  # a few lateral lanes for visual context
    band = lane_w * 0.8
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9, 5.5), sharex=True)

    foot1 = 2 * p + 2 * w_a   # single-deep: each pallet owns an aisle face
    foot2 = 2 * p + w_a       # 2-deep: shared aisle face
    saving = (1.0 - foot2 / foot1) * 100.0

    # ---- Panel 1: conventional single-deep — 2 pallets, 2 aisle faces ----
    ax1.set_title("Conventional single-deep — every pallet fronts its own aisle "
                  f"(depth {foot1:.2f} m for 2 pallets)", fontsize=10)
    y = 0.0
    for _ in range(n_lines):
        _draw_lane(ax1, 0, y, p, band, "#9ec8f0", "pallet")
        _draw_lane(ax1, p + w_a, y, p, band, "#9ec8f0", "pallet")
        y += lane_w
    for ax_x0 in (p, 2 * p + w_a):
        ax1.add_patch(patches.Rectangle((ax_x0, -0.3), w_a, n_lines * lane_w,
                      facecolor="#dddddd", edgecolor="none", zorder=0))
        ax1.text(ax_x0 + w_a / 2, n_lines * lane_w - 0.2, "aisle",
                 ha="center", fontsize=8, color="#555555")

    # ---- Panel 2: deep-stacked 2-deep — 2 pallets, 1 aisle face ----
    ax2.set_title("Deep-stacked d=2 — blocker+target share one aisle, target dug out "
                  f"(depth {foot2:.2f} m, −{saving:.0f}% floor)", fontsize=10)
    y = 0.0
    for _ in range(n_lines):
        _draw_lane(ax2, 0, y, p, band, "#f0c89e", "blocker")
        _draw_lane(ax2, p, y, p, band, "#e08a3c", "target")
        y += lane_w
    ax2.add_patch(patches.Rectangle((2 * p, -0.3), w_a, n_lines * lane_w,
                  facecolor="#dddddd", edgecolor="none", zorder=0))
    ax2.text(2 * p + w_a / 2, n_lines * lane_w - 0.2, "aisle",
             ha="center", fontsize=8, color="#555555")

    for ax in (ax1, ax2):
        ax.set_xlim(-0.5, foot1 + 0.5)
        ax.set_ylim(-0.5, n_lines * lane_w + 0.3)
        ax.set_ylabel("lateral (m)")
        ax.set_aspect("equal")
    ax2.set_xlabel("depth (m)  →  aisle = wasted floor")
    fig.suptitle("Floor-area comparison for the same 2 pallets "
                 "(dimensions from Map01)", fontsize=11)
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    fig.savefig(path, dpi=150)
    plt.close(fig)


# --------------------------------------------------------------------------- #
def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--aisle", type=float, default=2.5,
                        help="working-aisle width w_a in m (default 2.5 = pre_dock_distance)")
    parser.add_argument("--dmax", type=int, default=5,
                        help="max stacking depth to tabulate (default 5)")
    parser.add_argument("--depth", type=float, default=None,
                        help="override pallet depth pitch p (default: derived from Map01)")
    parser.add_argument("--lane", type=float, default=None,
                        help="override lateral lane width W (default: derived from Map01)")
    args = parser.parse_args()

    dims = derive_dimensions_from_stage(_PRIM_FILE)
    p = args.depth if args.depth is not None else dims["pallet_depth_m"]
    lane_w = args.lane if args.lane is not None else dims["lane_width_m"]
    w_a = args.aisle

    rows = density_table(p, w_a, lane_w, args.dmax)
    print_table(rows, dims, w_a)

    csv_path = os.path.join(_RESULT_DIR, "space_density.csv")
    density_png = os.path.join(_RESULT_DIR, "space_density.png")
    layout_png = os.path.join(_RESULT_DIR, "space_layout.png")
    write_csv(rows, csv_path)
    plot_density(rows, density_png)
    plot_layout(dims, p, w_a, lane_w, layout_png)
    print("Wrote:")
    print(f"  {csv_path}")
    print(f"  {density_png}")
    print(f"  {layout_png}")


if __name__ == "__main__":
    main()
