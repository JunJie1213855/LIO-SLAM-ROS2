#!/usr/bin/env python3
"""Evaluate a TUM trajectory against NTU-VIRAL ground_truth.csv.

The Leica ground truth only carries positions (orientation is constant/zero).
This script linearly interpolates the ground-truth position at each estimated
pose timestamp, applies a rigid SE(3) Umeyama alignment (scale fixed to one)
and reports absolute trajectory error (ATE) statistics.
"""

import argparse
import csv
import json
from pathlib import Path

import numpy as np


def read_tum(path):
    data = np.loadtxt(path)
    if data.ndim == 1:
        data = data.reshape(1, -1)
    if data.shape[1] < 8:
        raise ValueError(f"{path}: expected TUM with at least 8 columns")
    order = np.argsort(data[:, 0], kind="stable")
    data = data[order]
    return data[:, 0], data[:, 1:4]


def read_ground_truth(path):
    times = []
    positions = []
    with Path(path).open(newline="") as stream:
        reader = csv.DictReader(stream)
        if not reader.fieldnames or "field.header.stamp" not in reader.fieldnames:
            raise ValueError(f"{path}: expected the NTU-VIRAL ground_truth.csv header")
        for row in reader:
            times.append(int(row["field.header.stamp"]) * 1e-9)
            positions.append([
                float(row["field.pose.position.x"]),
                float(row["field.pose.position.y"]),
                float(row["field.pose.position.z"]),
            ])
    times = np.asarray(times, dtype=np.float64)
    positions = np.asarray(positions, dtype=np.float64)
    order = np.argsort(times, kind="stable")
    return times[order], positions[order]


def umeyama_rigid(src, dst):
    src = np.asarray(src, dtype=np.float64)
    dst = np.asarray(dst, dtype=np.float64)
    mu_src = src.mean(axis=0)
    mu_dst = dst.mean(axis=0)
    cov = (dst - mu_dst).T @ (src - mu_src) / len(src)
    u, _, vt = np.linalg.svd(cov)
    correction = np.eye(3)
    if np.linalg.det(u) * np.linalg.det(vt) < 0:
        correction[2, 2] = -1.0
    rotation = u @ correction @ vt
    translation = mu_dst - rotation @ mu_src
    return rotation, translation


def ate_metrics(error, times):
    rmse = float(np.sqrt(np.mean(error**2)))
    return {
        "ate_rmse_m": rmse,
        "ate_mean_m": float(error.mean()),
        "ate_median_m": float(np.median(error)),
        "ate_max_m": float(error.max()),
        "n": int(len(error)),
        "duration_s": float(times[-1] - times[0]) if len(times) > 1 else 0.0,
    }


def evaluate(trajectory, ground_truth, skip_start_s=2.0):
    est_time, est_pos = read_tum(trajectory)
    gt_time, gt_pos = read_ground_truth(ground_truth)
    mask = (est_time >= gt_time[0]) & (est_time <= gt_time[-1])
    est_time = est_time[mask]
    est_pos = est_pos[mask]
    if len(est_time) < 10:
        raise ValueError("Fewer than 10 estimated poses overlap the ground truth")

    gt_at_est = np.column_stack([np.interp(est_time, gt_time, gt_pos[:, axis]) for axis in range(3)])
    rotation, translation = umeyama_rigid(est_pos, gt_at_est)
    aligned = est_pos @ rotation.T + translation
    error = np.linalg.norm(aligned - gt_at_est, axis=1)
    result = {
        "trajectory": str(trajectory),
        "ground_truth": str(ground_truth),
        "n_est": int(len(est_time)),
        "n_gt": int(len(gt_time)),
        "overlap_start_s": float(est_time[0]),
        "overlap_end_s": float(est_time[-1]),
        "gt_duration_s": float(gt_time[-1] - gt_time[0]),
        "gt_path_length_m": float(np.linalg.norm(np.diff(gt_pos, axis=0), axis=1).sum()),
        "est_path_length_m": float(np.linalg.norm(np.diff(est_pos, axis=0), axis=1).sum()),
        "alignment_rotation_deg": float(np.degrees(np.arccos(np.clip((np.trace(rotation) - 1) / 2, -1, 1)))),
        "alignment_translation_m": [float(value) for value in translation],
        **ate_metrics(error, est_time),
    }
    if skip_start_s > 0:
        keep = est_time >= est_time[0] + skip_start_s
        if np.count_nonzero(keep) >= 10:
            result["ate_excluding_start"] = {
                "skip_s": skip_start_s,
                **ate_metrics(error[keep], est_time[keep]),
            }
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trajectory", type=Path, required=True)
    parser.add_argument("--ground-truth", type=Path, required=True)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--skip-start", type=float, default=2.0)
    args = parser.parse_args()
    result = evaluate(args.trajectory, args.ground_truth, args.skip_start)
    text = json.dumps(result, indent=2, ensure_ascii=False)
    if args.output:
        args.output.write_text(text + "\n")
    print(text)


if __name__ == "__main__":
    main()
