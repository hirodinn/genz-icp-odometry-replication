#!/usr/bin/env python3
"""Clean, unloaded, plugged-in timing rerun for GenZ-ICP voxel_size sensitivity.

Runs each voxel_size one at a time (no RViz, no recording), records /proc/loadavg
before and after each run, AC status, CPU%, RSS RAM, per-scan latency, exact
processed scan count (out of 1322), and compares accuracy against the earlier run.
"""

import argparse
import csv
import json
import subprocess
import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml

TOTAL_BAG_SCANS = 1322


def read_loadavg() -> str:
    return Path("/proc/loadavg").read_text(encoding="utf-8").strip()


def read_ac_online() -> str:
    for p in sorted(Path("/sys/class/power_supply").glob("AC*/online")):
        try:
            return p.read_text(encoding="utf-8").strip()
        except Exception:
            pass
    return "unknown"


def parse_kv(path: Path) -> dict:
    out = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        if ":" in line:
            k, v = line.split(":", 1)
            try:
                out[k.strip()] = float(v.strip())
            except ValueError:
                out[k.strip()] = v.strip()
    return out


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--values", nargs="+", type=float, default=[0.1, 0.15, 0.2, 0.3, 0.5, 0.75, 1.0])
    parser.add_argument("--play-rate", type=float, default=1.0)
    parser.add_argument("--out-root", default="results/sensitivity_timing_clean")
    parser.add_argument("--prev-root", default="results/sensitivity_voxel_size")
    args = parser.parse_args()

    repo_root = Path(__file__).resolve().parent.parent
    base_cfg = yaml.safe_load((repo_root / "config" / "exp07_baseline.yaml").read_text(encoding="utf-8"))
    out_root = repo_root / args.out_root
    prev_root = repo_root / args.prev_root
    out_root.mkdir(parents=True, exist_ok=True)
    cfg_dir = out_root / "configs"
    cfg_dir.mkdir(exist_ok=True)

    rows = []
    for val in args.values:
        tag = f"voxel_{str(val).replace('.', 'p')}"
        cfg = dict(base_cfg)
        cfg["voxel_size"] = float(val)
        cfg_file = cfg_dir / f"{tag}.yaml"
        cfg_file.write_text(yaml.safe_dump(cfg, sort_keys=False), encoding="utf-8")

        run_dir = out_root / tag
        load_before = read_loadavg()
        ac_before = read_ac_online()
        t0 = time.monotonic()

        print(f"\n>>> [{tag}] voxel_size={val} | load_before={load_before} | AC={ac_before}", flush=True)
        subprocess.run(
            [
                str(repo_root / "scripts" / "run_exp07.sh"),
                str(cfg_file),
                str(run_dir),
                str(args.play_rate),
                "false",
                f"voxel_size={val} (clean timing)",
            ],
            check=True,
        )
        wall_s = time.monotonic() - t0
        load_after = read_loadavg()

        ev = json.loads((run_dir / "eval_summary.json").read_text(encoding="utf-8"))
        st = parse_kv(run_dir / "run_stats.txt")
        odom_poses = int(ev["est_poses"])
        true_dropped = TOTAL_BAG_SCANS - odom_poses

        # Compare to previous run if present
        prev_ev_path = prev_root / f"{tag}_r1" / "eval_summary.json"
        prev_ate = float("nan")
        prev_poses = -1
        ate_delta = float("nan")
        if prev_ev_path.exists():
            prev_ev = json.loads(prev_ev_path.read_text(encoding="utf-8"))
            prev_ate = float(prev_ev["ate_tip_evo_se3_no_scale_m"]["rmse"])
            prev_poses = int(prev_ev["est_poses"])
            ate_delta = float(ev["ate_tip_evo_se3_no_scale_m"]["rmse"]) - prev_ate

        # Append load metadata to run_stats.txt
        with open(run_dir / "run_stats.txt", "a", encoding="utf-8") as f:
            f.write(f"loadavg_before: {load_before}\n")
            f.write(f"loadavg_after: {load_after}\n")
            f.write(f"ac_online: {ac_before}\n")
            f.write(f"true_dropped_vs_1322: {true_dropped}\n")
            f.write(f"total_script_wall_s: {wall_s:.2f}\n")

        row = {
            "voxel_size": val,
            "odom_poses": odom_poses,
            "all_1322_processed": (odom_poses == TOTAL_BAG_SCANS),
            "true_dropped": true_dropped,
            "prev_poses": prev_poses,
            "ate_tip_rmse_m": float(ev["ate_tip_evo_se3_no_scale_m"]["rmse"]),
            "prev_ate_tip_rmse_m": prev_ate,
            "ate_delta_m": ate_delta,
            "ate_tip_mean_m": float(ev["ate_tip_evo_se3_no_scale_m"]["mean"]),
            "ate_tip_max_m": float(ev["ate_tip_evo_se3_no_scale_m"]["max"]),
            "hilti_local_score_tip": float(ev["hilti_score_local_tip"]["score"]),
            "sparse_rpe_rmse_m": float(ev["rpe_sparse_consecutive_5pairs_m"]["rmse"]),
            "sparse_rpe_mean_m": float(ev["rpe_sparse_consecutive_5pairs_m"]["mean"]),
            "latency_samples": int(st.get("latency_samples", 0)),
            "latency_mean_ms": float(st.get("latency_mean_ms", float("nan"))),
            "latency_median_ms": float(st.get("latency_median_ms", float("nan"))),
            "latency_p95_ms": float(st.get("latency_p95_ms", float("nan"))),
            "latency_max_ms": float(st.get("latency_max_ms", float("nan"))),
            "cpu_mean_pct": float(st.get("cpu_mean_pct", float("nan"))),
            "cpu_max_pct": float(st.get("cpu_max_pct", float("nan"))),
            "rss_mean_mb": float(st.get("rss_mean_mb", float("nan"))),
            "rss_max_mb": float(st.get("rss_max_mb", float("nan"))),
            "loadavg_before": load_before,
            "loadavg_after": load_after,
            "ac_online": ac_before,
            "script_wall_s": round(wall_s, 2),
        }
        rows.append(row)
        print(
            f"<<< [{tag}] poses={odom_poses}/1322 (drop={true_dropped}) | "
            f"ATE={row['ate_tip_rmse_m']:.4f}m (delta={row['ate_delta_m']:+.4f}m) | "
            f"score={row['hilti_local_score_tip']:.2f} | lat_mean={row['latency_mean_ms']:.2f}ms "
            f"p95={row['latency_p95_ms']:.2f}ms max={row['latency_max_ms']:.2f}ms | "
            f"cpu={row['cpu_mean_pct']:.1f}% | rss_max={row['rss_max_mb']:.1f}MB | load_after={load_after}",
            flush=True,
        )
        time.sleep(2)

    csv_path = out_root / "timing_summary.csv"
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    (out_root / "timing_summary.json").write_text(json.dumps(rows, indent=2), encoding="utf-8")

    md = [
        "# Clean Timing Sensitivity Study: `voxel_size` (Hilti'22 `exp07_long_corridor`)",
        "",
        "Run on AC power with heavy background processes closed, no RViz, no screen recording, `rate=1.0`.",
        "",
        "| `voxel_size` [m] | Poses / 1322 | Dropped | ATE RMSE [m] | Δ ATE vs prev [m] | Sparse RPE RMSE [m] | Local Hilti Score | Latency mean / p95 / max [ms] | CPU mean / max [%] | RSS mean / peak [MB] | Load (1m) before → after |",
        "|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|",
    ]
    for r in rows:
        lb = r["loadavg_before"].split()[0]
        la = r["loadavg_after"].split()[0]
        md.append(
            f"| {r['voxel_size']:.2f} | {r['odom_poses']} | {r['true_dropped']} "
            f"| {r['ate_tip_rmse_m']:.4f} | {r['ate_delta_m']:+.4f} "
            f"| {r['sparse_rpe_rmse_m']:.4f} | {r['hilti_local_score_tip']:.2f} "
            f"| {r['latency_mean_ms']:.2f} / {r['latency_p95_ms']:.2f} / {r['latency_max_ms']:.2f} "
            f"| {r['cpu_mean_pct']:.1f} / {r['cpu_max_pct']:.1f} "
            f"| {r['rss_mean_mb']:.1f} / {r['rss_max_mb']:.1f} "
            f"| {lb} → {la} |"
        )
    (out_root / "timing_table.md").write_text("\n".join(md) + "\n", encoding="utf-8")

    # Log-scale accuracy + latency + memory plot
    xs = [r["voxel_size"] for r in rows]
    ate = [r["ate_tip_rmse_m"] for r in rows]
    rpe = [r["sparse_rpe_rmse_m"] for r in rows]
    lat_m = [r["latency_mean_ms"] for r in rows]
    lat_p95 = [r["latency_p95_ms"] for r in rows]
    rss_pk = [r["rss_max_mb"] for r in rows]
    drops = [r["true_dropped"] for r in rows]

    plt.rcParams.update({"font.size": 10, "figure.dpi": 200})
    fig, axes = plt.subplots(1, 3, figsize=(13.5, 4.2))

    axes[0].plot(xs, ate, "o-", lw=1.8, ms=6, color="#0072B2", label="ATE RMSE (tip)")
    axes[0].plot(xs, rpe, "s--", lw=1.3, ms=5, color="#CC79A7", label="Sparse RPE RMSE (5 pairs)")
    axes[0].axvline(0.2, color="gray", ls="--", lw=0.9, label="exp07.yaml (0.2 m)")
    axes[0].set_yscale("log")
    axes[0].set_xlabel("voxel_size [m]")
    axes[0].set_ylabel("Error [m] (log scale)")
    axes[0].set_title("Accuracy vs. voxel_size (log scale)")
    axes[0].grid(True, which="both", alpha=0.3)
    axes[0].legend(fontsize=8, loc="upper left")

    axes[1].plot(xs, lat_m, "^-", lw=1.8, ms=6, color="#009E73", label="Mean latency")
    axes[1].plot(xs, lat_p95, "v:", lw=1.3, ms=5, color="#E69F00", label="p95 latency")
    axes[1].axvline(0.2, color="gray", ls="--", lw=0.9, label="exp07.yaml (0.2 m)")
    axes[1].axhline(100.0, color="red", ls=":", lw=1.0, label="10 Hz budget (100 ms)")
    axes[1].set_xlabel("voxel_size [m]")
    axes[1].set_ylabel("Per-scan E2E latency [ms]")
    axes[1].set_title("Runtime vs. voxel_size (unloaded, AC)")
    axes[1].grid(True, alpha=0.3)
    axes[1].legend(fontsize=8, loc="upper right")

    axes[2].plot(xs, rss_pk, "D-", lw=1.8, ms=5, color="#D55E00", label="Peak RSS RAM")
    axes[2].axvline(0.2, color="gray", ls="--", lw=0.9, label="exp07.yaml (0.2 m)")
    axes[2].set_xlabel("voxel_size [m]")
    axes[2].set_ylabel("Peak RSS RAM [MB]")
    axes[2].set_title("Memory Footprint vs. voxel_size")
    axes[2].grid(True, alpha=0.3)
    axes[2].legend(fontsize=8, loc="upper right")
    for x, d, y in zip(xs, drops, rss_pk):
        if d > 0:
            axes[2].annotate(f"{d} drops", (x, y), xytext=(6, -12), textcoords="offset points", fontsize=7.5, color="#B00020")

    fig.suptitle("GenZ-ICP Sensitivity to voxel_size (Clean Timing Rerun, AC Power, No RViz)", fontsize=11, fontweight="bold")
    fig.tight_layout()
    fig.savefig(out_root / "sensitivity_timing_clean.png", bbox_inches="tight")
    plt.close(fig)
    print("\nSaved clean timing summary to", out_root, flush=True)


if __name__ == "__main__":
    main()

