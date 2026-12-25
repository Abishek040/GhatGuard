#!/usr/bin/env python3
"""
GHATGUARD — Real Hardware CSV Log Analyzer
Computes empirical metrics from a CSV captured by tools/serial_logger.py.
Distinct from simulation results: only run on physically recorded logs.
"""

from __future__ import annotations

import argparse
import csv
import statistics
import sys
from collections import Counter
from pathlib import Path


def main() -> None:
    ap = argparse.ArgumentParser(description="Analyze a GHATGUARD hardware CSV log")
    ap.add_argument("csv_path", type=Path, help="Path to recorded CSV log in logs/")
    args = ap.parse_args()

    if not args.csv_path.exists():
        print(f"ERROR: file not found: {args.csv_path}")
        sys.exit(1)

    with args.csv_path.open("r", newline="") as f:
        rows = list(csv.DictReader(f))

    if not rows:
        print("No data rows found.")
        return

    risk_counts = Counter(r["risk"] for r in rows)
    bl_counts = Counter(r["baseline"] for r in rows)
    rssi = [int(r["rssi_dbm"]) for r in rows if int(r["rssi_dbm"]) > -140]
    ages = [float(r["peer_age_s"]) for r in rows if float(r["peer_age_s"]) >= 0]
    pdrs = [float(r["pdr"]) for r in rows if float(r["pdr"]) > 0]
    overlaps = [float(r["overlap_s"]) for r in rows if float(r["overlap_s"]) > 0]

    dur_s = (int(rows[-1]["t_ms"]) - int(rows[0]["t_ms"])) / 1000.0
    print(f"=== GHATGUARD Hardware Log Summary: {args.csv_path.name} ===")
    print(f"Samples        : {len(rows)} ({dur_s:.1f} s duration)")
    print(f"GhatGuard risk : {dict(risk_counts)}")
    print(f"Baseline risk  : {dict(bl_counts)}")
    if rssi:
        print(f"RSSI (dBm)     : mean={statistics.mean(rssi):.1f}, min={min(rssi)}, max={max(rssi)}")
    if ages:
        print(f"Peer age (s)   : mean={statistics.mean(ages):.2f}, max={max(ages):.2f}")
    if pdrs:
        print(f"Final PDR      : {pdrs[-1]*100:.1f}%")
    if overlaps:
        print(f"Max overlap (s): {max(overlaps):.2f}")


if __name__ == "__main__":
    main()
