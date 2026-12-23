#!/usr/bin/env python3
"""Generate publication-quality reliability evaluation plots from real benchmark CSV."""

import argparse
import csv
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def main() -> None:
    parser = argparse.ArgumentParser(description='Generate reliability plots from benchmark CSV')
    parser.add_argument(
        '--results-dir',
        type=str,
        default='/home/mar/ros2_portfolio/resilient_amr_ws/docs/results',
    )
    args, _ = parser.parse_known_args()

    csv_path = os.path.join(args.results_dir, 'reliability_benchmark.csv')
    with open(csv_path, 'r', encoding='utf-8') as fh:
        rows = list(csv.DictReader(fh))

    fault_rows = [r for r in rows if int(r['test_id']) > 1]
    labels = [r['scenario'].replace('_', '\n') for r in fault_rows]
    det_ms = [float(r['detection_latency_ms']) for r in fault_rows]
    rec_ms = [float(r['recovery_time_ms']) for r in fault_rows]
    colors = [
        '#d9534f' if r['expected_health'] == 'CRITICAL' else '#f0ad4e'
        for r in fault_rows
    ]

    # Plot 1: Fault Detection Latency & Recovery Verification Time
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 8.5), sharex=True)
    x = np.arange(len(labels))

    bars1 = ax1.bar(x, det_ms, color=colors, edgecolor='#222222', width=0.6)
    ax1.set_ylim(0, max(det_ms) * 1.18)
    ax1.set_ylabel('Detection Latency (ms)', fontsize=11, fontweight='bold')
    ax1.set_title(
        'Resilient AMR Reliability Benchmark — Fault Detection Latency & Verified Recovery Time',
        fontsize=13,
        fontweight='bold',
    )
    from matplotlib.patches import Patch
    ax1.legend(
        handles=[
            Patch(facecolor='#f0ad4e', edgecolor='#222', label='DEGRADED Fault'),
            Patch(facecolor='#d9534f', edgecolor='#222', label='CRITICAL Fault'),
        ],
        loc='upper right',
    )
    ax1.grid(axis='y', linestyle='--', alpha=0.45)
    for bar, val in zip(bars1, det_ms):
        ax1.text(
            bar.get_x() + bar.get_width() / 2.0,
            val + max(det_ms) * 0.025,
            f'{val:.0f} ms',
            ha='center',
            va='bottom',
            fontsize=9,
        )

    rec_s = [v / 1000.0 for v in rec_ms]
    bars2 = ax2.bar(x, rec_s, color='#2a9d8f', edgecolor='#222222', width=0.6)
    ax2.set_ylim(0, max(rec_s) * 1.20)
    ax2.set_ylabel('Recovery Time (s)\n(incl. 3.0s Hysteresis)', fontsize=11, fontweight='bold')
    ax2.set_xticks(x)
    ax2.set_xticklabels(labels, fontsize=8.5)
    ax2.grid(axis='y', linestyle='--', alpha=0.45)
    for idx, (bar, val) in enumerate(zip(bars2, rec_s)):
        lbl = 'FAIL-SAFE\nLATCH' if idx == len(rec_s) - 1 and val >= 14.9 else f'{val:.2f} s'
        ax2.text(
            bar.get_x() + bar.get_width() / 2.0,
            val + max(rec_s) * 0.025,
            lbl,
            ha='center',
            va='bottom',
            fontsize=8.5,
        )

    fig.tight_layout()
    out1 = os.path.join(args.results_dir, 'fault_detection_and_recovery_latency.png')
    fig.savefig(out1, dpi=160)
    plt.close(fig)

    # Plot 2: Normal vs Fault-Injected Localization Error & Stopping Distance
    all_labels = [r['scenario'].replace('_', '\n') for r in rows]
    loc_mean = [float(r['mean_loc_error_m']) for r in rows]
    loc_max = [float(r['max_loc_error_m']) for r in rows]
    stop_dist = [float(r['stop_distance_m']) for r in rows]

    fig2, (bx1, bx2) = plt.subplots(2, 1, figsize=(12.5, 8.5), sharex=True)
    xa = np.arange(len(all_labels))
    w = 0.36
    bx1.bar(xa - w / 2, loc_mean, width=w, label='Mean Localization Error (m)', color='#3a86ff', edgecolor='#222')
    bx1.bar(xa + w / 2, loc_max, width=w, label='Max Localization Error (m)', color='#8338ec', edgecolor='#222')
    bx1.set_ylabel('AMCL vs Ground-Truth\nError (m)', fontsize=11, fontweight='bold')
    bx1.set_title(
        'Normal Operation vs Fault-Injected Operation — Localization Error & Post-Fault Travel',
        fontsize=13,
        fontweight='bold',
    )
    bx1.legend(loc='upper right')
    bx1.grid(axis='y', linestyle='--', alpha=0.45)

    bar_colors = ['#2ecc71'] + [
        '#e74c3c' if r['expected_health'] == 'CRITICAL' else '#f39c12'
        for r in fault_rows
    ]
    bars_d = bx2.bar(xa, stop_dist, color=bar_colors, edgecolor='#222222', width=0.58)
    bx2.set_ylim(0, max(stop_dist) * 1.22)
    bx2.set_ylabel('Distance Traveled (m)\n(Baseline / Post-Fault)', fontsize=11, fontweight='bold')
    bx2.set_xticks(xa)
    bx2.set_xticklabels(all_labels, fontsize=8.2)
    bx2.grid(axis='y', linestyle='--', alpha=0.45)
    for bar, val in zip(bars_d, stop_dist):
        bx2.text(
            bar.get_x() + bar.get_width() / 2.0,
            val + max(stop_dist) * 0.025,
            f'{val:.2f}m',
            ha='center',
            va='bottom',
            fontsize=8.5,
        )

    fig2.tight_layout()
    out2 = os.path.join(args.results_dir, 'normal_vs_fault_localization_and_safety.png')
    fig2.savefig(out2, dpi=160)
    plt.close(fig2)

    print(f'Generated plots:\n  {out1}\n  {out2}')


if __name__ == '__main__':
    main()
