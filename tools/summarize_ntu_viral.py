#!/usr/bin/env python3
"""Collect NTU-VIRAL benchmark runs and write per-run accuracy/JSON/CSV/markdown."""

import argparse
import csv
import json
from pathlib import Path
import statistics

from evaluate_ntu_viral import evaluate, read_tum


METHOD_LABELS = {
    "superlio_fixed": "Super-LIO (fixed)",
    "se3lio": "SE(3)-LIO",
    "weg_adaptive_only": "WEG-LIO (adaptive only)",
    "weg_adaptive_weg": "WEG-LIO (adaptive+WEG, 100/512)",
}
SEQUENCES = ("eee_01", "sbs_01", "nya_01")


def timer_value(summary, stage, field, default=None):
    value = summary.get("timer", {}).get(stage, {}).get(field)
    return default if value is None else value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path("test_results/ntu_viral"))
    parser.add_argument("--dataset", type=Path, default=Path("/home/ros/dataset/NTU-VIRAL"))
    parser.add_argument("--skip-start", type=float, default=2.0)
    args = parser.parse_args()

    rows = []
    for method_dir in sorted(args.root.iterdir()):
        if not method_dir.is_dir() or method_dir.name not in METHOD_LABELS:
            continue
        for sequence in SEQUENCES:
            run_dir = method_dir / sequence
            summary_path = run_dir / "summary.json"
            trajectory = run_dir / "trajectory.tum"
            ground_truth = args.dataset / sequence / "ground_truth.csv"
            if not summary_path.is_file() or not trajectory.is_file() or not ground_truth.is_file():
                continue
            summary = json.loads(summary_path.read_text())
            evaluation = evaluate(trajectory, ground_truth, args.skip_start)
            (run_dir / "evaluation.json").write_text(json.dumps(evaluation, indent=2) + "\n")
            row = {
                "method": method_dir.name,
                "method_label": METHOD_LABELS[method_dir.name],
                "sequence": sequence,
                "valid": summary.get("valid"),
                "rate": summary.get("rate"),
                "wall_s": summary.get("wall_s"),
                "bag_duration_s": summary.get("bag_duration_s"),
                "actual_replay_rate": summary.get("actual_replay_rate"),
                "odom_messages": summary.get("odometry_messages"),
                "sent_lidar": summary.get("sent_lidar"),
                "state_process_mean_ms": timer_value(summary, "StateProcess", "mean_ms"),
                "state_process_median_ms": timer_value(summary, "StateProcess", "median_ms"),
                "state_process_p95_ms": timer_value(summary, "StateProcess", "p95_ms"),
                "observe_mean_ms": timer_value(summary, "Observe", "mean_ms"),
                "undistort_mean_ms": timer_value(summary, "undistort", "mean_ms"),
                "downsample_mean_ms": timer_value(summary, "downsample_avg", "mean_ms"),
                "map_update_mean_ms": timer_value(summary, "map_update", "mean_ms"),
                "batch_select_mean_ms": timer_value(summary, "batch_select", "mean_ms"),
                "cpu_seconds_per_odom_ms": summary.get("cpu_seconds_per_odom", 0) * 1000,
                "equivalent_cores_mean": summary.get("equivalent_cores_mean"),
                "equivalent_cores_peak": summary.get("equivalent_cores_peak"),
                "max_threads": summary.get("max_threads"),
                "rss_mean_mib": summary.get("rss_mean_mib"),
                "rss_peak_mib": summary.get("rss_peak_mib"),
                "ate_rmse_m": evaluation.get("ate_rmse_m"),
                "ate_mean_m": evaluation.get("ate_mean_m"),
                "ate_median_m": evaluation.get("ate_median_m"),
                "ate_max_m": evaluation.get("ate_max_m"),
                "ate_excluding_start_rmse_m": evaluation.get("ate_excluding_start", {}).get("ate_rmse_m"),
                "n_assoc": evaluation.get("n"),
                "n_est": evaluation.get("n_est"),
                "gt_path_length_m": evaluation.get("gt_path_length_m"),
            }
            rows.append(row)

    if not rows:
        raise SystemExit(f"No complete runs found below {args.root}")

    fields = list(rows[0])
    with (args.root / "summary.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    (args.root / "summary.json").write_text(json.dumps(rows, indent=2) + "\n")

    methods = sorted({row["method"] for row in rows}, key=list(METHOD_LABELS).index)
    lines = [
        "# NTU-VIRAL benchmark summary",
        "",
        "Per-run results; see each run directory for raw `summary.json`, `resources.csv`, "
        "`trajectory.tum`, `evaluation.json`, and `node.log`.",
        "",
        "## Per sequence",
        "",
        "| Method | Sequence | Odom frames | Wall (s) | StateProcess mean/p95 (ms) | CPU cores mean/peak | RSS mean/peak (MiB) | ATE RMSE (m) | ATE max (m) |",
        "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for row in rows:
        sp = (
            f"{row['state_process_mean_ms']:.2f}/{row['state_process_p95_ms']:.2f}"
            if row["state_process_mean_ms"] is not None else "—"
        )
        lines.append(
            f"| {row['method_label']} | {row['sequence']} | {row['odom_messages']} | "
            f"{row['wall_s']:.1f} | {sp} | "
            f"{row['equivalent_cores_mean']:.2f}/{row['equivalent_cores_peak']:.2f} | "
            f"{row['rss_mean_mib']:.1f}/{row['rss_peak_mib']:.1f} | "
            f"{row['ate_rmse_m']:.3f} | {row['ate_max_m']:.3f} |"
        )
    lines += [
        "",
        "## Method means",
        "",
        "| Method | Mean ATE RMSE (m) | Max ATE max (m) | Mean CPU cores | Peak CPU cores | Mean RSS (MiB) | Peak RSS (MiB) | Mean StateProcess (ms) |",
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for method in methods:
        group = [row for row in rows if row["method"] == method]
        if not group:
            continue
        ate = [row["ate_rmse_m"] for row in group]
        cpu = [row["equivalent_cores_mean"] for row in group]
        cpu_peak = [row["equivalent_cores_peak"] for row in group]
        rss = [row["rss_mean_mib"] for row in group]
        rss_peak = [row["rss_peak_mib"] for row in group]
        sp = [row["state_process_mean_ms"] for row in group if row["state_process_mean_ms"] is not None]
        lines.append(
            f"| {METHOD_LABELS[method]} | {statistics.mean(ate):.3f} | "
            f"{max(row['ate_max_m'] for row in group):.3f} | {statistics.mean(cpu):.2f} | "
            f"{max(cpu_peak):.2f} | {statistics.mean(rss):.1f} | {max(rss_peak):.1f} | "
            f"{statistics.mean(sp):.2f} |"
            if sp else
            f"| {METHOD_LABELS[method]} | {statistics.mean(ate):.3f} | "
            f"{max(row['ate_max_m'] for row in group):.3f} | {statistics.mean(cpu):.2f} | "
            f"{max(cpu_peak):.2f} | {statistics.mean(rss):.1f} | {max(rss_peak):.1f} | — |"
        )
    (args.root / "summary.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
