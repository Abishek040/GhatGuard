#!/usr/bin/env python3
"""
GHATGUARD — Simulation Analysis & Publication-Quality Plot Generator
Reads CSV outputs from simulation/results/ and generates PNG plots in simulation/plots/.
All figures are explicitly labeled as SIMULATION RESULTS (not physical hardware tests).
"""

from __future__ import annotations

import csv
from pathlib import Path
from typing import Dict, List

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
RESULTS_DIR = ROOT / "simulation" / "results"
PLOTS_DIR = ROOT / "simulation" / "plots"
PLOTS_DIR.mkdir(parents=True, exist_ok=True)

RISK_MAP = {"SAFE": 0, "CAUTION": 1, "DANGER": 2}
RISK_COLORS = {0: "#2e7d32", 1: "#f9a825", 2: "#c62828"}

plt.rcParams.update({
    "figure.dpi": 150,
    "axes.grid": True,
    "grid.alpha": 0.25,
    "font.size": 10,
    "axes.titlesize": 11,
    "axes.titleweight": "bold",
})


def load_csv(path: Path) -> List[Dict[str, str]]:
    with path.open("r", newline="") as f:
        return list(csv.DictReader(f))


def plot_head_on_intervals() -> None:
    rows = load_csv(RESULTS_DIR / "scenario_head_on_conflict.csv")
    t = np.array([float(r["t_s"]) for r in rows])
    etl = np.array([float(r["ego_tl"]) for r in rows])
    eth = np.array([float(r["ego_th"]) for r in rows])
    ptl = np.array([float(r["peer_tl"]) for r in rows])
    pth = np.array([float(r["peer_th"]) for r in rows])
    gg = np.array([RISK_MAP[r["ghatguard_risk"]] for r in rows])
    bl = np.array([RISK_MAP[r["baseline_risk"]] for r in rows])
    ov = np.array([float(r["overlap_s"]) for r in rows])

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9.5, 6.2), sharex=True,
                                   gridspec_kw={"height_ratios": [2.1, 1.0]})

    ax1.fill_between(t, np.minimum(etl, 20), np.minimum(eth, 20),
                     color="#1565c0", alpha=0.28, label="Vehicle A ETA interval [t_low, t_high]")
    ax1.fill_between(t, np.minimum(ptl, 20), np.minimum(pth, 20),
                     color="#d84315", alpha=0.28, label="Vehicle B ETA interval [t_low, t_high]")
    ax1.plot(t, ov, color="#6a1b9a", lw=1.8, linestyle="--", label="Interval overlap duration (s)")
    ax1.axhline(10.0, color="#455a64", lw=1.0, linestyle=":", label="Warning horizon T_H = 10 s")
    ax1.set_ylim(0, 18)
    ax1.set_ylabel("Arrival Time / Overlap (s)")
    ax1.set_title("Head-On Blind Curve: Arrival-Time Intervals (SIMULATION)")
    ax1.legend(loc="upper right", fontsize=8.5)

    ax2.step(t, gg, where="post", color="#1b5e20", lw=2.2, label="GhatGuard (Uncertainty-Aware)")
    ax2.step(t, bl + 0.08, where="post", color="#c62828", lw=1.6, linestyle="--",
             label="Baseline (Fixed Distance)")
    ax2.set_yticks([0, 1, 2])
    ax2.set_yticklabels(["SAFE", "CAUTION", "DANGER"])
    ax2.set_ylim(-0.3, 2.4)
    ax2.set_xlabel("Simulation Time (s)")
    ax2.set_ylabel("Warning State")
    ax2.legend(loc="upper right", fontsize=8.5)

    fig.tight_layout()
    out = PLOTS_DIR / "arrival_intervals_head_on.png"
    fig.savefig(out)
    plt.close(fig)
    print(f"[PLOT] {out.name}")


def plot_uncertainty_and_loss() -> None:
    r_unc = load_csv(RESULTS_DIR / "scenario_high_gps_uncertainty.csv")
    r_los = load_csv(RESULTS_DIR / "scenario_lora_packet_loss.csv")

    fig, axes = plt.subplots(2, 2, figsize=(11, 6.2), sharex="col")

    # Left: High GPS uncertainty
    t1 = np.array([float(r["t_s"]) for r in r_unc])
    hdop = np.array([float(r["hdop"]) for r in r_unc])
    gg1 = np.array([RISK_MAP[r["ghatguard_risk"]] for r in r_unc])
    bl1 = np.array([RISK_MAP[r["baseline_risk"]] for r in r_unc])

    axes[0, 0].plot(t1, hdop, color="#ef6c00", lw=2.0)
    axes[0, 0].axhline(6.0, color="#c62828", lw=1.0, linestyle=":", label="HDOP reliability limit")
    axes[0, 0].axvspan(4, 14, color="#ffe082", alpha=0.25, label="Hill-canyon multipath")
    axes[0, 0].set_ylabel("GPS HDOP")
    axes[0, 0].set_title("(a) GPS Uncertainty Spike (SIMULATION)")
    axes[0, 0].legend(fontsize=8)

    axes[1, 0].step(t1, gg1, where="post", color="#1b5e20", lw=2.2, label="GhatGuard")
    axes[1, 0].step(t1, bl1 + 0.08, where="post", color="#c62828", lw=1.6, linestyle="--", label="Baseline")
    axes[1, 0].set_yticks([0, 1, 2])
    axes[1, 0].set_yticklabels(["SAFE", "CAUTION", "DANGER"])
    axes[1, 0].set_ylim(-0.3, 2.4)
    axes[1, 0].set_xlabel("Time (s)")
    axes[1, 0].set_ylabel("Warning State")
    axes[1, 0].legend(fontsize=8)

    # Right: LoRa Packet Loss / Timeout
    t2 = np.array([float(r["t_s"]) for r in r_los])
    age = np.array([float(r["peer_age_s"]) for r in r_los])
    age_plot = np.where(age < 0, 5.5, age)
    gg2 = np.array([RISK_MAP[r["ghatguard_risk"]] for r in r_los])
    bl2 = np.array([RISK_MAP[r["baseline_risk"]] for r in r_los])

    axes[0, 1].plot(t2, age_plot, color="#6a1b9a", lw=2.0, label="Peer packet age (s)")
    axes[0, 1].axhline(1.5, color="#f9a825", lw=1.0, linestyle=":", label="Stale (1.5 s)")
    axes[0, 1].axhline(3.0, color="#c62828", lw=1.0, linestyle="--", label="Timeout (3.0 s)")
    axes[0, 1].axvspan(5, 12, color="#e1bee7", alpha=0.25, label="RF occlusion dropout")
    axes[0, 1].set_ylabel("Packet Age (s)")
    axes[0, 1].set_title("(b) LoRa Dropout / Fail-Safe Test (SIMULATION)")
    axes[0, 1].legend(fontsize=8)

    axes[1, 1].step(t2, gg2, where="post", color="#1b5e20", lw=2.2, label="GhatGuard (Fail-Safe)")
    axes[1, 1].step(t2, bl2 + 0.08, where="post", color="#c62828", lw=1.6, linestyle="--",
                    label="Baseline (Silent SAFE!)")
    axes[1, 1].set_yticks([0, 1, 2])
    axes[1, 1].set_yticklabels(["SAFE", "CAUTION", "DANGER"])
    axes[1, 1].set_ylim(-0.3, 2.4)
    axes[1, 1].set_xlabel("Time (s)")
    axes[1, 1].legend(fontsize=8)

    fig.tight_layout()
    out = PLOTS_DIR / "uncertainty_and_loss_response.png"
    fig.savefig(out)
    plt.close(fig)
    print(f"[PLOT] {out.name}")


def plot_hairpin_false_alarm() -> None:
    rows = load_csv(RESULTS_DIR / "scenario_hairpin_false_alarm.csv")
    t = np.array([float(r["t_s"]) for r in rows])
    dist = np.array([float(r["straight_dist_m"]) for r in rows])
    gg = np.array([RISK_MAP[r["ghatguard_risk"]] for r in rows])
    bl = np.array([RISK_MAP[r["baseline_risk"]] for r in rows])

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9.2, 5.5), sharex=True)
    ax1.plot(t, dist, color="#0277bd", lw=2.0, label="Straight-line GPS distance (m)")
    ax1.axhline(25.0, color="#c62828", lw=1.1, linestyle="--", label="Baseline DANGER threshold (25 m)")
    ax1.set_ylim(0, 35)
    ax1.set_ylabel("Distance (m)")
    ax1.set_title("Adjacent Non-Conflicting Hairpin Legs: False-Alarm Rejection (SIMULATION)")
    ax1.legend(fontsize=8.5)

    ax2.step(t, gg, where="post", color="#1b5e20", lw=2.2, label="GhatGuard (Route-Aware -> SAFE)")
    ax2.step(t, bl + 0.08, where="post", color="#c62828", lw=1.8, linestyle="--",
             label="Baseline (False DANGER Alarm)")
    ax2.set_yticks([0, 1, 2])
    ax2.set_yticklabels(["SAFE", "CAUTION", "DANGER"])
    ax2.set_ylim(-0.3, 2.4)
    ax2.set_xlabel("Time (s)")
    ax2.set_ylabel("Warning State")
    ax2.legend(fontsize=8.5)

    fig.tight_layout()
    out = PLOTS_DIR / "hairpin_false_alarm_comparison.png"
    fig.savefig(out)
    plt.close(fig)
    print(f"[PLOT] {out.name}")


def plot_monte_carlo_summary() -> None:
    rows = load_csv(RESULTS_DIR / "monte_carlo_summary.csv")
    labels = ["Conflict Recall\n(higher better)", "False DANGER Rate\n(lower better)", "Silent SAFE on\nLink Loss (lower better)"]

    gg = rows[0]
    bl = rows[1]
    gg_vals = [float(gg["recall"]) * 100.0, float(gg["false_danger_rate"]) * 100.0,
               float(gg["silent_safe_on_loss"]) / 10.0]  # % of 1000 trials
    bl_vals = [float(bl["recall"]) * 100.0, float(bl["false_danger_rate"]) * 100.0,
               float(bl["silent_safe_on_loss"]) / 10.0]

    x = np.arange(len(labels))
    w = 0.34
    fig, ax = plt.subplots(figsize=(8.6, 4.8))
    b1 = ax.bar(x - w / 2, gg_vals, w, color="#2e7d32", label="GhatGuard (Uncertainty-Aware)")
    b2 = ax.bar(x + w / 2, bl_vals, w, color="#c62828", label="Fixed-Threshold Baseline")

    for bars in (b1, b2):
        for bar in bars:
            h = bar.get_height()
            ax.annotate(f"{h:.1f}%", xy=(bar.get_x() + bar.get_width() / 2, h),
                        xytext=(0, 3), textcoords="offset points", ha="center", va="bottom", fontsize=9)

    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.set_ylabel("Percentage (%)")
    ax.set_ylim(0, 115)
    ax.set_title("1000-Trial Monte Carlo Benchmark: GhatGuard vs Baseline (SIMULATION)")
    ax.legend()
    fig.tight_layout()
    out = PLOTS_DIR / "monte_carlo_comparison.png"
    fig.savefig(out)
    plt.close(fig)
    print(f"[PLOT] {out.name}")


def plot_lora_sf_tradeoff() -> None:
    rows = load_csv(RESULTS_DIR / "lora_sf_tradeoff.csv")
    sf = np.array([int(r["sf"]) for r in rows])
    toa = np.array([float(r["toa_ms"]) for r in rows])
    rate = np.array([float(r["max_rate_hz_2node"]) for r in rows])

    fig, ax1 = plt.subplots(figsize=(8.4, 4.6))
    ax2 = ax1.twinx()

    ax1.bar(sf, toa, width=0.52, color="#1565c0", alpha=0.82, label="Time-on-Air (ms)")
    ax2.plot(sf, rate, color="#d84315", marker="o", lw=2.2, label="Max 2-node update rate (Hz)")

    for s_val, t_val in zip(sf, toa):
        ax1.annotate(f"{t_val:.0f} ms", xy=(s_val, t_val), xytext=(0, 3),
                     textcoords="offset points", ha="center", fontsize=8)

    ax1.set_xlabel("LoRa Spreading Factor (SF), BW=125 kHz, CR=4/5, Payload=40 B")
    ax1.set_ylabel("Packet Time-on-Air (ms)", color="#1565c0")
    ax2.set_ylabel("Max 2-Node Exchange Rate (Hz)", color="#d84315")
    ax1.set_title("SX1278 LoRa Airtime vs Update Rate Trade-off (ANALYTICAL MODEL)")
    ax1.set_xticks(sf)
    ax1.set_ylim(0, max(toa) * 1.18)

    lines1, labels1 = ax1.get_legend_handles_labels()
    lines2, labels2 = ax2.get_legend_handles_labels()
    ax1.legend(lines1 + lines2, labels1 + labels2, loc="upper left")

    fig.tight_layout()
    out = PLOTS_DIR / "lora_sf_tradeoff.png"
    fig.savefig(out)
    plt.close(fig)
    print(f"[PLOT] {out.name}")


def main() -> None:
    plot_head_on_intervals()
    plot_uncertainty_and_loss()
    plot_hairpin_false_alarm()
    plot_monte_carlo_summary()
    plot_lora_sf_tradeoff()
    print(f"=== All plots generated in {PLOTS_DIR} ===")


if __name__ == "__main__":
    main()
