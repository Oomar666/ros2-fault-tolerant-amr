#!/usr/bin/env python3
"""Generate v2 reliability benchmark plots and v1-vs-v2 comparison charts."""

import argparse
import csv
import json
import os

import matplotlib
from matplotlib.patches import Patch
import numpy as np

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402


def main() -> None:
    parser = argparse.ArgumentParser(description='Generate v2 reliability plots')
    parser.add_argument(
        '--results-dir',
        type=str,
        default='/home/mar/ros2_portfolio/resilient_amr_v2_ws/docs/results',
    )
    args, _ = parser.parse_known_args()

    csv_path = os.path.join(args.results_dir, 'reliability_benchmark.csv')
    with open(csv_path, 'r', encoding='utf-8') as fh:
        rows = list(csv.DictReader(fh))

    fault_rows = [r for r in rows if int(r['test_id']) > 1]
    labels = [r['scenario'].replace('_', '\n') for r in fault_rows]
    sim_det = [float(r['sim_detection_latency_ms']) for r in fault_rows]
    wall_det = [float(r['wall_detection_latency_ms']) for r in fault_rows]
    sim_rec = [float(r['sim_recovery_time_ms']) / 1000.0 for r in fault_rows]

    # Plot 1: Sim-Time vs Wall-Time Detection Latency & Verified Recovery Time
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(13, 8.8), sharex=True)
    x = np.arange(len(labels))
    w = 0.38

    b_sim = ax1.bar(
        x - w / 2, sim_det, width=w, color='#1d3557', edgecolor='#222', label='Sim-Time Latency'
    )
    ax1.bar(
        x + w / 2, wall_det, width=w, color='#f4a261', edgecolor='#222', label='Wall-Clock Latency'
    )
    ax1.set_ylim(0, max(max(wall_det), max(sim_det)) * 1.22)
    ax1.set_ylabel('Detection Latency (ms)', fontsize=11, fontweight='bold')
    ax1.set_title(
        'Resilient AMR v2 Benchmark — Sim-Time vs Wall-Clock Detection Latency & Recovery Time',
        fontsize=13,
        fontweight='bold',
    )
    ax1.legend(loc='upper right')
    ax1.grid(axis='y', linestyle='--', alpha=0.45)
    for bar, val in zip(b_sim, sim_det):
        ax1.text(
            bar.get_x() + bar.get_width() / 2.0,
            val + max(wall_det) * 0.02,
            f'{val:.0f}',
            ha='center',
            va='bottom',
            fontsize=8,
        )

    rec_colors = [
        '#2a9d8f' if r['category'] != 'autonomous_docking' else '#457b9d'
        for r in fault_rows
    ]
    bars2 = ax2.bar(x, sim_rec, color=rec_colors, edgecolor='#222', width=0.58)
    ax2.set_ylim(0, max(sim_rec) * 1.22)
    ax2.set_ylabel('Sim Recovery / Dock Time (s)', fontsize=11, fontweight='bold')
    ax2.set_xticks(x)
    ax2.set_xticklabels(labels, fontsize=8.0)
    ax2.legend(
        handles=[
            Patch(facecolor='#2a9d8f', edgecolor='#222', label='Verified Recovery / Op Reset'),
            Patch(facecolor='#457b9d', edgecolor='#222', label='Autonomous Return-to-Dock'),
        ],
        loc='upper left',
    )
    ax2.grid(axis='y', linestyle='--', alpha=0.45)
    for bar, val in zip(bars2, sim_rec):
        ax2.text(
            bar.get_x() + bar.get_width() / 2.0,
            val + max(sim_rec) * 0.025,
            f'{val:.2f}s',
            ha='center',
            va='bottom',
            fontsize=8.5,
        )

    fig.tight_layout()
    out1 = os.path.join(args.results_dir, 'fault_detection_and_recovery_latency_v2.png')
    fig.savefig(out1, dpi=160)
    plt.close(fig)

    # Plot 2: Localization Error & Post-Fault Stopping Distance
    all_labels = [r['scenario'].replace('_', '\n') for r in rows]
    loc_mean = [float(r['mean_loc_error_m']) for r in rows]
    loc_max = [float(r['max_loc_error_m']) for r in rows]
    stop_dist = [float(r['stop_distance_m']) for r in rows]

    fig2, (bx1, bx2) = plt.subplots(2, 1, figsize=(13, 8.8), sharex=True)
    xa = np.arange(len(all_labels))
    bx1.bar(
        xa - w / 2, loc_mean, width=w, label='Mean Loc Error (m)', color='#3a86ff', edgecolor='#222'
    )
    bx1.bar(
        xa + w / 2, loc_max, width=w, label='Max Loc Error (m)', color='#8338ec', edgecolor='#222'
    )
    bx1.set_ylim(0, max(loc_max) * 1.18)
    bx1.set_ylabel('AMCL vs Ground-Truth\nError (m)', fontsize=11, fontweight='bold')
    bx1.set_title(
        'Resilient AMR v2 — Normal vs Fault-Injected Localization Error (with C++ EKF Sensor Gate)',
        fontsize=13,
        fontweight='bold',
    )
    bx1.legend(loc='upper right')
    bx1.grid(axis='y', linestyle='--', alpha=0.45)

    bar_colors = ['#2ecc71'] + [
        '#e74c3c' if r['expected_health'] == 'CRITICAL' else '#f39c12'
        for r in fault_rows
    ]
    bars_d = bx2.bar(xa, stop_dist, color=bar_colors, edgecolor='#222', width=0.58)
    bx2.set_ylim(0, max(stop_dist) * 1.22)
    bx2.set_ylabel('Post-Fault Travel / Dock Err (m)', fontsize=11, fontweight='bold')
    bx2.set_xticks(xa)
    bx2.set_xticklabels(all_labels, fontsize=7.8)
    bx2.grid(axis='y', linestyle='--', alpha=0.45)
    for bar, val in zip(bars_d, stop_dist):
        bx2.text(
            bar.get_x() + bar.get_width() / 2.0,
            val + max(stop_dist) * 0.025,
            f'{val:.2f}m',
            ha='center',
            va='bottom',
            fontsize=8.2,
        )

    fig2.tight_layout()
    out2 = os.path.join(args.results_dir, 'normal_vs_fault_localization_v2.png')
    fig2.savefig(out2, dpi=160)
    plt.close(fig2)

    # Plot 3: v1 vs v2 Improvement Comparison (when both summaries exist)
    v1_path = os.path.join(args.results_dir, 'v1_baseline_summary.json')
    v2_path = os.path.join(args.results_dir, 'reliability_benchmark_summary.json')
    if os.path.exists(v1_path) and os.path.exists(v2_path):
        with open(v1_path, 'r', encoding='utf-8') as f1, open(v2_path, 'r', encoding='utf-8') as f2:
            v1 = json.load(f1)
            v2 = json.load(f2)

        fig3, axes = plt.subplots(1, 3, figsize=(13, 4.5))
        panels = [
            ('Sim Real-Time Factor\n(Higher is Better)', 0.433, v2['measured_rtf'], 'x'),
            (
                'Mean Fault Detection\n(Wall ms, Lower is Better)',
                v1['mean_detection_latency_ms'],
                v2['mean_wall_detection_latency_ms'],
                'ms',
            ),
            (
                'Fault Mean Loc Error\n(m, Lower is Better)',
                v1['fault_mean_loc_error_m'],
                v2['fault_mean_loc_error_m'],
                'm',
            ),
        ]
        for ax, (title, val1, val2, unit) in zip(axes, panels):
            bars = ax.bar(
                ['v1', 'v2'],
                [val1, val2],
                color=['#adb5bd', '#2a9d8f'],
                edgecolor='#222',
                width=0.5,
            )
            ax.set_title(title, fontsize=11, fontweight='bold')
            ax.set_ylim(0, max(val1, val2) * 1.25)
            ax.grid(axis='y', linestyle='--', alpha=0.45)
            for b, v in zip(bars, [val1, val2]):
                fmt = f'{v:.3f}{unit}' if unit != 'ms' else f'{v:.0f}{unit}'
                ax.text(
                    b.get_x() + b.get_width() / 2.0,
                    v + max(val1, val2) * 0.03,
                    fmt,
                    ha='center',
                    va='bottom',
                    fontsize=10,
                    fontweight='bold',
                )
        fig3.suptitle(
            'Resilient AMR — Measured v1 vs v2 Engineering Improvements',
            fontsize=13,
            fontweight='bold',
        )
        fig3.tight_layout()
        out3 = os.path.join(args.results_dir, 'v1_vs_v2_comparison.png')
        fig3.savefig(out3, dpi=160)
        plt.close(fig3)
        print(f'Generated v1 vs v2 plot: {out3}')

    print(f'Generated v2 plots:\n  {out1}\n  {out2}')


if __name__ == '__main__':
    main()
