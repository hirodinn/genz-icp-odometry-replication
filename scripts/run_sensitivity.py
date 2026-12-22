#!/usr/bin/env python3
"""Phase 4 (Bonus): Parameter sensitivity study on GenZ-ICP `voxel_size`.

Reads config/exp07_baseline.yaml, varies `voxel_size` over 6 values while keeping
every other parameter fixed, runs each configuration, evaluates ATE, sparse RPE,
local Hilti score, runtime, CPU, and RAM, and produces a summary table + plots.
"""

import argparse
import csv
import json
import subprocess
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--values", nargs="+", type=float, default=[0.1, 0.15, 0.2, 0.3, 0.5, 0.75, 1.0])
    parser.add_argument("--runs", type=int, default=1, help="Repetitions per value (set 3 to check variance)")
    parser.add_argument("--play-rate", type=float, default=1.0)
    parser.add_argument("--out-root", default="results/sensitivity_voxel_size")
    args = parser.parse_args()

    repo_root = Path(__file__).resolve().parent.parent
    base_cfg_path = repo_root / "config" / "exp07_baseline.yaml"
    base_cfg = yaml.safe_load(base_cfg_path.read_text(encoding="utf-8"))
    out_root = repo_root / args.out_root
    out_root.mkdir(parents=True, exist_ok=True)
    cfg_dir = out_root / "configs"
    cfg_dir.mkdir(exist_ok=True)

    rows = []
    for val in args.values:
        cfg = dict(base_cfg)
        cfg["voxel_size"] = float(val)
        cfg_file = cfg_dir / f"voxel_{str(val).replace('.', 'p')}.yaml"
        cfg_file.write_text(yaml.safe_dump(cfg, sort_keys=False), encoding="utf-8")

        for r in range(1, args.runs + 1):
            run_name = f"voxel_{str(val).replace('.', 'p')}_r{r}"
            run_dir = out_root / run_name
            eval_json = run_dir / "eval_summary.json"
            stats_txt = run_dir / "run_stats.txt"
            if not eval_json.exists() or not stats_txt.exists():
                print(f"\n>>> Running {run_name} (voxel_size={val}, run {r}/{args.runs})...")
                subprocess.run(
                    [
                        str(repo_root / "scripts" / "run_exp07.sh"),
                        str(cfg_file),
                        str(run_dir),
                        str(args.play_rate),
                        "false",
                        f"voxel_size={val} (run {r})",
                    ],
                    check=True,
                )
            else:
                print(f">>> Reusing existing results for {run_name}")

            ev = json.loads(eval_json.read_text(encoding="utf-8"))
            st = {}
            for line in stats_txt.read_text(encoding="utf-8").splitlines():
                if ":" in line:
                    k, v = line.split(":", 1)
                    try:
                        st[k.strip()] = float(v.strip())
                    except ValueError:
                        pass

            rows.append({
                "voxel_size": val,
                "run": r,
                "odom_poses": int(ev["est_poses"]),
                "approx_dropped": int(st.get("approx_dropped", -1)),
                "ate_tip_rmse_m": ev["ate_tip_evo_se3_no_scale_m"]["rmse"],
                "ate_tip_mean_m": ev["ate_tip_evo_se3_no_scale_m"]["mean"],
                "ate_tip_max_m": ev["ate_tip_evo_se3_no_scale_m"]["max"],
                "hilti_local_score_tip": ev["hilti_score_local_tip"]["score"],
                "sparse_rpe_rmse_m": ev["rpe_sparse_consecutive_5pairs_m"]["rmse"],
                "sparse_rpe_mean_m": ev["rpe_sparse_consecutive_5pairs_m"]["mean"],
                "latency_mean_ms": st.get("latency_mean_ms", float("nan")),
                "latency_p95_ms": st.get("latency_p95_ms", float("nan")),
                "cpu_mean_pct": st.get("cpu_mean_pct", float("nan")),
                "rss_max_mb": st.get("rss_max_mb", float("nan")),
            })

    # Save raw CSV
    csv_path = out_root / "sensitivity_raw.csv"
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    # Aggregate by voxel_size
    agg = []
    for val in args.values:
        sub = [r for r in rows if r["voxel_size"] == val]
        def msd(k):
            arr = np.asarray([x[k] for x in sub], dtype=float)
            return float(np.nanmean(arr)), float(np.nanstd(arr))
        ate_m, ate_s = msd("ate_tip_rmse_m")
        rpe_m, rpe_s = msd("sparse_rpe_rmse_m")
        lat_m, lat_s = msd("latency_mean_ms")
        sc_m, sc_s = msd("hilti_local_score_tip")
        cpu_m, _ = msd("cpu_mean_pct")
        rss_m, _ = msd("rss_max_mb")
        drop_m, _ = msd("approx_dropped")
        agg.append({
            "voxel_size": val,
            "n_runs": len(sub),
            "ate_rmse_mean_m": ate_m, "ate_rmse_std_m": ate_s,
            "sparse_rpe_rmse_mean_m": rpe_m, "sparse_rpe_rmse_std_m": rpe_s,
            "hilti_score_mean": sc_m, "hilti_score_std": sc_s,
            "latency_mean_ms": lat_m, "latency_std_ms": lat_s,
            "cpu_mean_pct": cpu_m, "rss_max_mb": rss_m, "dropped_mean": drop_m,
        })

    (out_root / "sensitivity_summary.json").write_text(json.dumps(agg, indent=2), encoding="utf-8")

    # Markdown table
    md = [
        "# Sensitivity Study: `voxel_size` (Hilti'22 `exp07_long_corridor`)",
        "",
        f"Baseline value in `config/exp07_baseline.yaml`: `0.2` m (`runs` per setting: {args.runs}). All other parameters fixed.",
        "",
        "| `voxel_size` [m] | ATE RMSE [m] (mean±std) | Sparse RPE RMSE [m] (5 pairs) | Local Hilti Score | Latency [ms] | CPU [%] | Peak RSS [MB] | Dropped |",
        "|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for a in agg:
        md.append(
            f"| {a['voxel_size']:.2f} | {a['ate_rmse_mean_m']:.4f} ± {a['ate_rmse_std_m']:.4f} "
            f"| {a['sparse_rpe_rmse_mean_m']:.4f} ± {a['sparse_rpe_rmse_std_m']:.4f} "
            f"| {a['hilti_score_mean']:.2f} | {a['latency_mean_ms']:.2f} ± {a['latency_std_ms']:.2f} "
            f"| {a['cpu_mean_pct']:.1f} | {a['rss_max_mb']:.1f} | {a['dropped_mean']:.1f} |"
        )
    (out_root / "sensitivity_table.md").write_text("\n".join(md) + "\n", encoding="utf-8")

    # Plot
    xs = [a["voxel_size"] for a in agg]
    fig, axes = plt.subplots(1, 3, figsize=(13.5, 4.0))
    plt.rcParams.update({"font.size": 10, "figure.dpi": 180})

    axes[0].errorbar(xs, [a["ate_rmse_mean_m"] * 100 for a in agg],
                     yerr=[a["ate_rmse_std_m"] * 100 for a in agg], fmt="o-", color="#0072B2", capsize=3)
    axes[0].axvline(0.2, color="gray", ls="--", lw=0.9, label="exp07.yaml (0.2 m)")
    axes[0].set_xlabel("voxel_size [m]")
    axes[0].set_ylabel("ATE RMSE [cm]")
    axes[0].set_title("ATE Translation RMSE")
    axes[0].grid(True, alpha=0.3)
    axes[0].legend(fontsize=8)

    axes[1].errorbar(xs, [a["sparse_rpe_rmse_mean_m"] * 100 for a in agg],
                     yerr=[a["sparse_rpe_rmse_std_m"] * 100 for a in agg], fmt="s-", color="#CC79A7", capsize=3)
    axes[1].axvline(0.2, color="gray", ls="--", lw=0.9, label="exp07.yaml (0.2 m)")
    axes[1].set_xlabel("voxel_size [m]")
    axes[1].set_ylabel("Sparse RPE RMSE [cm]")
    axes[1].set_title("Sparse Consecutive-Pair RPE (5 pairs)")
    axes[1].grid(True, alpha=0.3)
    axes[1].legend(fontsize=8)

    axes[2].errorbar(xs, [a["latency_mean_ms"] for a in agg],
                     yerr=[a["latency_std_ms"] for a in agg], fmt="^-", color="#009E73", capsize=3)
    axes[2].axvline(0.2, color="gray", ls="--", lw=0.9, label="exp07.yaml (0.2 m)")
    axes[2].axhline(100.0, color="red", ls=":", lw=0.9, label="10 Hz budget (100 ms)")
    axes[2].set_xlabel("voxel_size [m]")
    axes[2].set_ylabel("Mean per-frame latency [ms]")
    axes[2].set_title("Runtime per Scan")
    axes[2].grid(True, alpha=0.3)
    axes[2].legend(fontsize=8)

    fig.suptitle("GenZ-ICP Sensitivity to voxel_size (Hilti'22 exp07_long_corridor)", fontsize=11, fontweight="bold")
    fig.tight_layout()
    fig.savefig(out_root / "sensitivity_voxel_size.png", bbox_inches="tight")
    plt.close(fig)
    print("\nSaved sensitivity study results to", out_root)


if __name__ == "__main__":
    main()

