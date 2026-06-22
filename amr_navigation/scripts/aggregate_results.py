#!/usr/bin/env python3
"""Aggregate per-run mission result JSONs into one comparison CSV.

The planner overwrites ``result/latest_result.json`` every run, so each run must
be archived first (see ``archive_run`` below or do it by hand)::

    cp result/latest_result.json result/runs/collab_N2_rep1.json

This script then globs ``result/runs/*.json`` and flattens the timing / distance
KPIs into a single table for the time-vs-throughput comparison (collaborative in
this workspace, single-AMR archived from the Capstone__workspace_one_amr folder).

Filename convention (mode, order-count N, repetition):

    {mode}_N{n}_rep{r}.json      e.g.  collab_N2_rep1.json , single_N4_rep3.json

Unparseable names still produce a row (mode/N/rep left blank) so nothing is
silently dropped. Runs whose ``status`` is not ``completed`` are kept but flagged
in the ``note`` column — a planner hang leaves status at ``running``.

Usage:
    python3 aggregate_results.py                      # defaults under <repo>/result
    python3 aggregate_results.py --runs DIR --out CSV
"""

from __future__ import annotations

import argparse
import csv
import glob
import json
import os
import re

# repo root = two levels up from amr_navigation/scripts/
_REPO_ROOT = os.path.dirname(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
)
_DEFAULT_RUNS_DIR = os.path.join(_REPO_ROOT, "result", "runs")
_DEFAULT_OUT_CSV = os.path.join(_REPO_ROOT, "result", "comparison.csv")

# {mode}_N{n}_rep{r}  — mode is any run of non-underscore chars; N and rep ints.
_NAME_RE = re.compile(r"^(?P<mode>[^_]+)_N(?P<n>\d+)_rep(?P<rep>\d+)$")

_AMR_FIELDS = (
    "active_total_sec",
    "nav2_total_sec",
    "manual_total_sec",
    "transport_total_sec",
    "wait_total_sec",
    "distance_total_m",
)

_COLUMNS = (
    ["source_file", "mode", "N", "rep", "status", "note",
     "num_orders", "total_processing_time_sec",
     "mission_start_time", "mission_end_time"]
    + [f"amr1_{f}" for f in _AMR_FIELDS]
    + [f"amr2_{f}" for f in _AMR_FIELDS]
)


def _parse_name(path: str) -> dict:
    """Pull mode / N / rep out of the filename; blanks if it does not match."""
    stem = os.path.splitext(os.path.basename(path))[0]
    match = _NAME_RE.match(stem)
    if not match:
        return {"mode": "", "N": "", "rep": ""}
    return {
        "mode": match.group("mode"),
        "N": int(match.group("n")),
        "rep": int(match.group("rep")),
    }


def _row_from_file(path: str) -> dict:
    with open(path, "r", encoding="utf-8") as handle:
        data = json.load(handle)

    name = _parse_name(path)
    status = data.get("status")
    note = "" if status == "completed" else f"INCOMPLETE (status={status})"

    row = {
        "source_file": os.path.basename(path),
        "mode": name["mode"],
        "N": name["N"],
        "rep": name["rep"],
        "status": status,
        "note": note,
        "num_orders": len(data.get("orders") or []),
        "total_processing_time_sec": data.get("total_processing_time_sec"),
        "mission_start_time": data.get("mission_start_time"),
        "mission_end_time": data.get("mission_end_time"),
    }
    for amr in ("amr1", "amr2"):
        block = data.get(amr) or {}
        for field in _AMR_FIELDS:
            row[f"{amr}_{field}"] = block.get(field)
    return row


def aggregate(runs_dir: str, out_csv: str) -> int:
    paths = sorted(glob.glob(os.path.join(runs_dir, "*.json")))
    if not paths:
        print(f"No result JSONs found in {runs_dir}")
        print("Archive runs first, e.g.:")
        print("  cp result/latest_result.json result/runs/collab_N2_rep1.json")
        return 0

    rows = []
    for path in paths:
        try:
            rows.append(_row_from_file(path))
        except (OSError, ValueError, json.JSONDecodeError) as exc:
            print(f"[skip] {path}: {exc}")

    # Sort by mode then N then rep for readable, chartable ordering.
    rows.sort(key=lambda r: (str(r["mode"]), str(r["N"]).zfill(3), str(r["rep"]).zfill(3)))

    os.makedirs(os.path.dirname(out_csv), exist_ok=True)
    with open(out_csv, "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=_COLUMNS)
        writer.writeheader()
        writer.writerows(rows)

    incomplete = sum(1 for r in rows if r["note"])
    print(f"Wrote {len(rows)} rows -> {out_csv}")
    if incomplete:
        print(f"WARNING: {incomplete} run(s) did not reach status=completed "
              "(see 'note' column).")
    return len(rows)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--runs", default=_DEFAULT_RUNS_DIR,
                        help=f"directory of archived run JSONs (default: {_DEFAULT_RUNS_DIR})")
    parser.add_argument("--out", default=_DEFAULT_OUT_CSV,
                        help=f"output CSV path (default: {_DEFAULT_OUT_CSV})")
    args = parser.parse_args()
    aggregate(args.runs, args.out)


if __name__ == "__main__":
    main()
