#!/usr/bin/env python3
"""Evaluate GenZ-ICP trajectory on Hilti'22 exp07_long_corridor."""

import argparse
import json
import subprocess
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml
from scipy.spatial.transform import Rotation


def load_hilti_gt(gt_path: Path) -> np.ndarray:
    """Return Nx8 array [timestamp, x, y, z, qx, qy, qz, qw]."""
    rows = []
    for line in gt_path.read_text(encoding="utf-8").splitlines():
        s = line.strip()
        if not s or s.startswith("#"):
            continue
        vals = [float(v) for v in s.split()]
        rows.append(vals[:8])
    return np.asarray(rows, dtype=np.float64)


def write_tum(path: Path, arr: np.ndarray) -> None:
    with open(path, "w", encoding="utf-8") as f:
        for r in arr:
            f.write(
                f"{r[0]:.9f} {r[1]:.9f} {r[2]:.9f} {r[3]:.9f} "
                f"{r[4]:.9f} {r[5]:.9f} {r[6]:.9f} {r[7]:.9f}\n"
            )


def load_tum(path: Path) -> np.ndarray:
    rows = []
    for line in path.read_text(encoding="utf-8").splitlines():
        s = line.strip()
        if not s or s.startswith("#"):
            continue
        rows.append([float(v) for v in s.split()[:8]])
    return np.asarray(rows, dtype=np.float64)


def make_se3(t, q_xyzw) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = Rotation.from_quat(q_xyzw).as_matrix()
    T[:3, 3] = t
    return T


def load_T_lidar_frames(calib_path: Path) -> tuple[np.ndarray, float, np.ndarray, float]:
    """Compute T_lidar_to_tip and T_lidar_to_imu from Hilti'22 lidar_calibration.yaml."""
    cal = yaml.safe_load(calib_path.read_text(encoding="utf-8"))
    lidar = cal["sensors"]["PandarXT-32"]["extrinsics"]
    tip = cal["sensors"]["measurement_tip"]["extrinsics"]
    T_imu_lidar = make_se3(lidar["translation"], lidar["quaternion"])
    T_imu_tip = make_se3(tip["translation"], tip["quaternion"])
    T_lidar_imu = np.linalg.inv(T_imu_lidar)
    T_lidar_tip = T_lidar_imu @ T_imu_tip
    return (
        T_lidar_tip, float(np.linalg.norm(T_lidar_tip[:3, 3])),
        T_lidar_imu, float(np.linalg.norm(T_lidar_imu[:3, 3])),
    )


def apply_right_extrinsic(tum: np.ndarray, T_lidar_tip: np.ndarray) -> np.ndarray:
    """For each T_L0_Lt, compute T_L0_Tipt = T_L0_Lt * T_lidar_tip."""
    out = np.zeros_like(tum)
    R_lt = T_lidar_tip[:3, :3]
    t_lt = T_lidar_tip[:3, 3]
    for i, r in enumerate(tum):
        R = Rotation.from_quat(r[4:8]).as_matrix()
        t = r[1:4]
        t_new = t + R @ t_lt
        R_new = R @ R_lt
        q_new = Rotation.from_matrix(R_new).as_quat()
        out[i, 0] = r[0]
        out[i, 1:4] = t_new
        out[i, 4:8] = q_new
    return out


def umeyama_se3(src: np.ndarray, dst: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Rigid SE(3) alignment (no scale) minimizing sum || R*src_i + t - dst_i ||^2."""
    mu_s = src.mean(axis=0)
    mu_d = dst.mean(axis=0)
    S = src - mu_s
    D = dst - mu_d
    H = S.T @ D / len(src)
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[-1, :] *= -1
        R = Vt.T @ U.T
    t = mu_d - R @ mu_s
    return R, t


def associate_nearest(gt: np.ndarray, est: np.ndarray, max_dt: float = 0.2):
    """Match each GT timestamp to nearest estimated pose timestamp."""
    est_t = est[:, 0]
    idx_list = []
    dt_list = []
    for t in gt[:, 0]:
        j = int(np.argmin(np.abs(est_t - t)))
        dt = float(est_t[j] - t)
        if abs(dt) > max_dt:
            raise RuntimeError(f"GT timestamp {t:.6f} has nearest est dt={dt:.3f}s (> {max_dt}s)")
        idx_list.append(j)
        dt_list.append(dt)
    return np.asarray(idx_list), np.asarray(dt_list)


def hilti_score_local(errors_m: np.ndarray) -> dict:
    """Local Hilti-threshold score per arXiv:2208.09825 Sec. V-D."""
    bins = {"lt_1cm": 0, "lt_3cm": 0, "lt_6cm": 0, "lt_10cm": 0, "ge_10cm": 0}
    pts = 0
    for e in errors_m:
        if e < 0.01:
            bins["lt_1cm"] += 1
            pts += 10
        elif e < 0.03:
            bins["lt_3cm"] += 1
            pts += 6
        elif e < 0.06:
            bins["lt_6cm"] += 1
            pts += 3
        elif e < 0.10:
            bins["lt_10cm"] += 1
            pts += 1
        else:
            bins["ge_10cm"] += 1
    score = (pts / (10.0 * len(errors_m))) * 100.0
    return {"bins": bins, "points": pts, "max_points": 10 * len(errors_m), "score": score}


def run_evo_ape(gt_tum: Path, est_tum: Path, evo_bin: str, zip_out: Path) -> dict:
    cmd = [
        evo_bin, "tum", str(gt_tum), str(est_tum),
        "-a", "-r", "trans_part", "--t_max_diff", "0.2",
        "--save_results", str(zip_out),
    ]
    res = subprocess.run(cmd, capture_output=True, text=True, check=True)
    # Parse evo stdout
    stats = {}
    for line in res.stdout.splitlines():
        parts = line.strip().split()
        if len(parts) == 2 and parts[0] in ("max", "mean", "median", "min", "rmse", "sse", "std"):
            stats[parts[0]] = float(parts[1])
    return {"stdout": res.stdout, "stats": stats, "cmd": " ".join(cmd)}


def sparse_consecutive_rpe(gt_pos: np.ndarray, est_pos_aligned: np.ndarray, gt_t: np.ndarray) -> dict:
    errs = []
    pairs = []
    for i in range(len(gt_pos) - 1):
        d_gt = gt_pos[i + 1] - gt_pos[i]
        d_est = est_pos_aligned[i + 1] - est_pos_aligned[i]
        dist_gt = float(np.linalg.norm(d_gt))
        dt_s = float(gt_t[i + 1] - gt_t[i])
        err = float(np.linalg.norm(d_est - d_gt))
        errs.append(err)
        pairs.append({
            "pair": f"{i}->{i+1}",
            "dt_s": dt_s,
            "gt_segment_m": dist_gt,
            "rpe_trans_m": err,
        })
    e = np.asarray(errs)
    return {
        "note": "SPARSE consecutive-pair translation RPE (5 pairs, 18-37 s apart); NOT comparable to dense fixed-delta RPE.",
        "mean": float(e.mean()),
        "rmse": float(np.sqrt(np.mean(e ** 2))),
        "median": float(np.median(e)),
        "std": float(e.std()),
        "min": float(e.min()),
        "max": float(e.max()),
        "pairs": pairs,
    }


def make_plots(out_dir: Path, gt_pos: np.ndarray, gt_t: np.ndarray, est_full_aligned: np.ndarray,
               est_matched_aligned: np.ndarray, ate_errs: np.ndarray, rpe_dict: dict, label: str) -> None:
    plt.rcParams.update({"font.size": 10, "figure.dpi": 180})

    # 1. Trajectory XY + XZ plot
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.6))
    ax = axes[0]
    ax.plot(est_full_aligned[:, 0], est_full_aligned[:, 1], "-", lw=1.4, color="#0072B2", label="GenZ-ICP (aligned)")
    ax.plot(gt_pos[:, 0], gt_pos[:, 1], "o--", ms=7, lw=1.0, color="#D55E00", label="Ground truth (6 prisms)")
    for i, (x, y) in enumerate(gt_pos[:, :2]):
        ax.annotate(f"P{i}", (x, y), xytext=(5, 5), textcoords="offset points", fontsize=8, color="#D55E00")
    ax.set_xlabel("X [m]")
    ax.set_ylabel("Y [m]")
    ax.set_title("Top-down Trajectory (XY, SE(3)-aligned)")
    ax.axis("equal")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="best", fontsize=9)

    ax = axes[1]
    ax.plot(est_full_aligned[:, 0], est_full_aligned[:, 2], "-", lw=1.4, color="#0072B2", label="GenZ-ICP (aligned)")
    ax.plot(gt_pos[:, 0], gt_pos[:, 2], "o--", ms=7, lw=1.0, color="#D55E00", label="Ground truth (6 prisms)")
    for i, (x, z) in enumerate(gt_pos[:, [0, 2]]):
        ax.annotate(f"P{i}", (x, z), xytext=(5, 5), textcoords="offset points", fontsize=8, color="#D55E00")
    ax.set_xlabel("X [m]")
    ax.set_ylabel("Z [m]")
    ax.set_title("Side-view Trajectory (XZ, SE(3)-aligned)")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="best", fontsize=9)

    fig.suptitle(f"Hilti'22 exp07_long_corridor — {label}", fontsize=11, fontweight="bold")
    fig.tight_layout()
    fig.savefig(out_dir / "trajectory_xy_xz.png", bbox_inches="tight")
    plt.close(fig)

    # 2. ATE & sparse RPE error plots
    t_rel = gt_t - gt_t[0]
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2))
    ax = axes[0]
    ax.bar([f"P{i}\n({t_rel[i]:.0f}s)" for i in range(len(ate_errs))], ate_errs * 100.0, color="#0072B2", alpha=0.88)
    for thresh, col, lbl in [(1, "green", "1 cm"), (3, "olive", "3 cm"), (6, "orange", "6 cm"), (10, "red", "10 cm")]:
        ax.axhline(thresh, color=col, ls="--", lw=0.9, label=f"Hilti {lbl}")
    ax.set_ylabel("ATE translation error [cm]")
    ax.set_title("Absolute Translation Error at 6 Prism Points")
    ax.grid(True, axis="y", alpha=0.3)
    ax.legend(loc="best", fontsize=8)

    ax = axes[1]
    pair_labels = [p["pair"] + f"\n({p['dt_s']:.0f}s)" for p in rpe_dict["pairs"]]
    rpe_vals_cm = [p["rpe_trans_m"] * 100.0 for p in rpe_dict["pairs"]]
    ax.bar(pair_labels, rpe_vals_cm, color="#CC79A7", alpha=0.88)
    ax.set_ylabel("Sparse RPE translation error [cm]")
    ax.set_title("Sparse Consecutive-Pair RPE (5 pairs, NOT fixed-delta)")
    ax.grid(True, axis="y", alpha=0.3)

    fig.suptitle(f"Error Breakdown — {label}", fontsize=11, fontweight="bold")
    fig.tight_layout()
    fig.savefig(out_dir / "error_plots.png", bbox_inches="tight")
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--est-tum", required=True)
    parser.add_argument("--gt-file", required=True)
    parser.add_argument("--calib-file", required=True)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--evo-bin", required=True)
    parser.add_argument("--label", default="baseline (exp07.yaml)")
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    gt = load_hilti_gt(Path(args.gt_file))
    gt_tum_path = out_dir / "gt_sparse_6pts.tum"
    write_tum(gt_tum_path, gt)

    est_lidar = load_tum(Path(args.est_tum))
    T_lidar_tip, lever_arm, T_lidar_imu, lever_arm_imu = load_T_lidar_frames(Path(args.calib_file))
    est_tip = apply_right_extrinsic(est_lidar, T_lidar_tip)
    est_tip_path = out_dir / "traj_est_tip.tum"
    write_tum(est_tip_path, est_tip)
    est_imu = apply_right_extrinsic(est_lidar, T_lidar_imu)
    est_imu_path = out_dir / "traj_est_imu.tum"
    write_tum(est_imu_path, est_imu)

    # Run evo_ape for PRIMARY measurement_tip frame + secondary IMU and raw LiDAR frames
    evo_tip = run_evo_ape(gt_tum_path, est_tip_path, args.evo_bin, out_dir / "evo_ape_tip.zip")
    evo_imu = run_evo_ape(gt_tum_path, est_imu_path, args.evo_bin, out_dir / "evo_ape_imu.zip")
    evo_lidar = run_evo_ape(gt_tum_path, Path(args.est_tum), args.evo_bin, out_dir / "evo_ape_lidar.zip")

    # Compute exact per-point errors, Hilti local score, and sparse RPE in PRIMARY measurement_tip frame
    idx, dts = associate_nearest(gt, est_tip, max_dt=0.2)
    matched_pos = est_tip[idx, 1:4]
    gt_pos = gt[:, 1:4]
    R, t = umeyama_se3(matched_pos, gt_pos)
    matched_aligned = (R @ matched_pos.T).T + t
    full_aligned = (R @ est_tip[:, 1:4].T).T + t
    ate_errs = np.linalg.norm(matched_aligned - gt_pos, axis=1)

    # Save aligned full trajectory & GT alignment transform for RViz marker replay
    q_align = Rotation.from_matrix(R).as_quat()
    est_tip_aligned_tum = est_tip.copy()
    est_tip_aligned_tum[:, 1:4] = full_aligned
    for i in range(len(est_tip_aligned_tum)):
        R_i = Rotation.from_quat(est_tip[i, 4:8]).as_matrix()
        est_tip_aligned_tum[i, 4:8] = Rotation.from_matrix(R @ R_i).as_quat()
    # Also save GT transformed into odom frame for RViz visualization
    gt_in_odom = gt.copy()
    gt_in_odom[:, 1:4] = (R.T @ (gt_pos - t).T).T
    write_tum(out_dir / "gt_in_odom.tum", gt_in_odom)

    score_tip = hilti_score_local(ate_errs)

    # Secondary sensitivity table: IMU frame and raw PandarXT-32 frame
    idx_i, _ = associate_nearest(gt, est_imu, max_dt=0.2)
    R_i, t_i = umeyama_se3(est_imu[idx_i, 1:4], gt_pos)
    ate_errs_imu = np.linalg.norm((R_i @ est_imu[idx_i, 1:4].T).T + t_i - gt_pos, axis=1)
    score_imu = hilti_score_local(ate_errs_imu)

    idx_l, _ = associate_nearest(gt, est_lidar, max_dt=0.2)
    R_l, t_l = umeyama_se3(est_lidar[idx_l, 1:4], gt_pos)
    ate_errs_lidar = np.linalg.norm((R_l @ est_lidar[idx_l, 1:4].T).T + t_l - gt_pos, axis=1)
    score_lidar = hilti_score_local(ate_errs_lidar)

    rpe_sparse = sparse_consecutive_rpe(gt_pos, matched_aligned, gt[:, 0])

    make_plots(out_dir, gt_pos, gt[:, 0], full_aligned, matched_aligned, ate_errs, rpe_sparse, args.label)

    # Path length
    seg_lens = np.linalg.norm(np.diff(est_tip[:, 1:4], axis=0), axis=1)
    total_len = float(seg_lens.sum())

    summary = {
        "label": args.label,
        "primary_frame": "measurement_tip (per Hilti-Oxford arXiv:2208.09825 Sec. V-B)",
        "gt_points": int(len(gt)),
        "gt_note": "Sparse 6 position-only control points (8 cols t x y z qx qy qz qw; header misleadingly mentions id).",
        "est_poses": int(len(est_tip)),
        "est_path_length_m": total_len,
        "lever_arm_lidar_to_tip_m": lever_arm,
        "T_lidar_to_tip_translation_m": T_lidar_tip[:3, 3].tolist(),
        "lever_arm_lidar_to_imu_m": lever_arm_imu,
        "T_lidar_to_imu_translation_m": T_lidar_imu[:3, 3].tolist(),
        "assoc_dt_ms": (dts * 1000.0).tolist(),
        "ate_tip_evo_se3_no_scale_m": evo_tip["stats"],
        "ate_tip_per_point_m": ate_errs.tolist(),
        "hilti_score_local_tip": score_tip,
        "ate_imu_evo_se3_no_scale_m": evo_imu["stats"],
        "ate_imu_per_point_m": ate_errs_imu.tolist(),
        "hilti_score_local_imu": score_imu,
        "ate_lidar_evo_se3_no_scale_m": evo_lidar["stats"],
        "ate_lidar_per_point_m": ate_errs_lidar.tolist(),
        "hilti_score_local_lidar": score_lidar,
        "rpe_sparse_consecutive_5pairs_m": rpe_sparse,
        "alignment_tip_to_gt_R": R.tolist(),
        "alignment_tip_to_gt_t": t.tolist(),
        "alignment_tip_to_gt_q_xyzw": q_align.tolist(),
        "paper_p1_table_iv_p6": {
            "method": "GenZ-ICP",
            "bins": {"lt_1cm": 1, "lt_3cm": 1, "lt_6cm": 1, "lt_10cm": 1, "ge_10cm": 2},
            "score": 33.33,
            "note": "Official Hilti SLAM Challenge 2022 server evaluation.",
        },
        "paper_p2_table_ii_p13": {
            "method": "FAST-LIVO2 (Ours default / w normal)",
            "rmse_m": 0.067,
            "rmse_normal_m": 0.059,
            "note": "Scored on the Hilti official server; NOT directly comparable with local numbers.",
        },
    }
    (out_dir / "eval_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")

    # Save evo stdout verbatim
    (out_dir / "evo_ape_tip.txt").write_text(evo_tip["stdout"], encoding="utf-8")
    (out_dir / "evo_ape_imu.txt").write_text(evo_imu["stdout"], encoding="utf-8")
    (out_dir / "evo_ape_lidar.txt").write_text(evo_lidar["stdout"], encoding="utf-8")

    print(f"=== EVALUATION SUMMARY: {args.label} ===")
    print(f"PRIMARY FRAME: measurement_tip | GT points: {len(gt)} (sparse position-only) | Est poses: {len(est_tip)} | Path len: {total_len:.2f} m")
    print(f"Extrinsic lever arms: tip={lever_arm*100:.2f} cm | imu={lever_arm_imu*100:.2f} cm")
    print(f"[PRIMARY]   ATE tip   (evo SE(3), no scale): RMSE={evo_tip['stats']['rmse']:.4f} m, Mean={evo_tip['stats']['mean']:.4f} m, Max={evo_tip['stats']['max']:.4f} m")
    print(f"[SECONDARY] ATE imu   (evo SE(3), no scale): RMSE={evo_imu['stats']['rmse']:.4f} m, Mean={evo_imu['stats']['mean']:.4f} m, Max={evo_imu['stats']['max']:.4f} m")
    print(f"[SECONDARY] ATE lidar (raw, no offset):      RMSE={evo_lidar['stats']['rmse']:.4f} m, Mean={evo_lidar['stats']['mean']:.4f} m, Max={evo_lidar['stats']['max']:.4f} m")
    print(f"[PRIMARY]   Local Hilti score (tip):   {score_tip['score']:.2f} {score_tip['bins']}")
    print(f"[SECONDARY] Local Hilti score (imu):   {score_imu['score']:.2f} {score_imu['bins']}")
    print(f"[SECONDARY] Local Hilti score (lidar): {score_lidar['score']:.2f} {score_lidar['bins']}")
    print(f"P1 Table IV (p.6) GenZ-ICP official score: 33.33 (1, 1, 1, 1, 2)")
    print(f"Sparse consecutive RPE (5 pairs, tip): Mean={rpe_sparse['mean']:.4f} m, RMSE={rpe_sparse['rmse']:.4f} m, Max={rpe_sparse['max']:.4f} m")


if __name__ == "__main__":
    main()

