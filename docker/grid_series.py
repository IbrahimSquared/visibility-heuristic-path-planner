#!/usr/bin/env python3
"""Visibility compute time vs. grid size (paper Fig. 2) for the three C++ kernels
(Original = paper-era nested-loop sweep, Row-optimized serial, Parallel OpenMP sections)
and for brute-force ray casting, on empty n x n grids with the light source at the centre
(the setting of benchmarkSeries()). Uses the upstream `benchmark` mode, which also checks
the optimised kernels' fields for bitwise equality with the original one.

The authors' own raw Fig. 2 data (Samples/benchmark_results.txt: 20 repetitions x 60
log-spaced sizes 50..5000, columns: visibility us, ray-casting us, ratio) is averaged and
plotted next to ours.

Usage: grid_series.py <repo_dir> <out_dir>    env: DEMO_MAX_GRID (default 5000)
"""
import csv
import os
import re
import subprocess
import sys

import numpy as np

REPO = sys.argv[1] if len(sys.argv) > 1 else "/opt/vhpp"
OUT = sys.argv[2] if len(sys.argv) > 2 else "/out"
EXE = os.path.join(REPO, "visibility_heuristic_planner")
MAXN = int(os.environ.get("DEMO_MAX_GRID", "5000"))
SIZES = [n for n in (50, 100, 200, 500, 1000, 2000, 5000) if n <= MAXN]


def reps(n):
    return 20 if n <= 200 else 5 if n <= 1000 else 1


def cfg(n):
    path = os.path.join(OUT, f"empty_{n}.config")
    c = n // 2
    with open(path, "w") as f:
        f.write(f"""mode=1
ncols={n}
nrows={n}
nb_of_obstacles=0
minWidth=1
maxWidth=2
minHeight=1
maxHeight=2
randomSeed=0
seedValue=1
imagePath=none
start={{{c},{c}}}
end={{{n-1},{n-1}}}
max_iter=10
visibilityThreshold=0.5
lightStrength=1
timer=1
saveResults=0
saveCameFrom=0
saveLightSources=0
saveGlobalVisibility=0
saveLocalVisibility=0
saveVisibilityField=0
silent=0
ballRadius=1
""")
    return path


PAT = {
    "orig": r"Original\s+(\d+)",
    "row": r"Row-optimized \(serial\)\s*(\d+)\s+\S+\s+(EXACT|MISMATCH)",
    "par": r"Parallel \(sections\)\s+(\d+)\s+\S+\s+(EXACT|MISMATCH)",
    "ray": r"Raycasting computation time in us: (\d+)",
}


def main():
    os.makedirs(OUT, exist_ok=True)
    rows, all_exact = [], True
    for n in SIZES:
        path = cfg(n)
        acc = {k: [] for k in PAT}
        exact = True
        for _ in range(reps(n)):
            r = subprocess.run([EXE, "benchmark", path], cwd=REPO, capture_output=True,
                               text=True)
            out = r.stdout
            if r.returncode != 0:
                print(f"[series] n={n}: benchmark exited {r.returncode}\n{(out + r.stderr)[-800:]}")
                sys.exit(1)
            for k, p in PAT.items():
                m = re.search(p, out)
                if not m:
                    print(f"[series] n={n}: could not parse {k}\n{out[-800:]}")
                    sys.exit(1)
                acc[k].append(int(m.group(1)))
                if k in ("row", "par"):
                    exact &= m.group(2) == "EXACT"
        all_exact &= exact
        med = {k: float(np.median(v)) for k, v in acc.items()}
        best = min(med["row"], med["par"])
        row = dict(n=n, reps=reps(n), orig_us=med["orig"], row_us=med["row"], par_us=med["par"],
                   ray_us=med["ray"], ray_over_orig=med["ray"] / max(med["orig"], 1),
                   ray_over_best=med["ray"] / max(best, 1), exact=exact)
        rows.append(row)
        print(f"[series] {n}x{n}: original {med['orig']:.0f} us, row-opt {med['row']:.0f} us, "
              f"parallel {med['par']:.0f} us, raycasting {med['ray']:.0f} us -> ray/original "
              f"{row['ray_over_orig']:.1f}x, ray/best {row['ray_over_best']:.1f}x, "
              f"bitwise-equal={exact} (median of {reps(n)})", flush=True)

    with open(os.path.join(OUT, "grid_series.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    # Authors' raw Fig. 2 data
    ref = np.loadtxt(os.path.join(REPO, "Samples/benchmark_results.txt"))
    sz = np.round(50 * np.exp(np.log(100) * np.arange(60) / 59)).astype(int)
    rv = np.array([ref[k::60, 0].mean() for k in range(60)])
    rr = np.array([ref[k::60, 1].mean() for k in range(60)])
    with open(os.path.join(OUT, "authors_fig2_data.csv"), "w") as f:
        f.write("n,vis_us,ray_us,ratio\n")
        for k in range(60):
            f.write(f"{sz[k]},{rv[k]:.1f},{rr[k]:.1f},{rr[k]/rv[k]:.1f}\n")
    for n in SIZES:
        k = int(np.argmin(np.abs(sz - n)))
        print(f"[series] authors' data (Samples/benchmark_results.txt) at {sz[k]}x{sz[k]}: "
              f"visibility {rv[k]:.0f} us, raycasting {rr[k]:.0f} us, ratio {rr[k]/rv[k]:.1f}x")

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        N = np.array([r["n"] ** 2 for r in rows], float)
        fig, ax = plt.subplots(1, 2, figsize=(11, 4.2))
        ax[0].loglog(sz.astype(float) ** 2, rv, "k--", lw=1, label="authors: proposed (Samples)")
        ax[0].loglog(sz.astype(float) ** 2, rr, "k:", lw=1, label="authors: ray casting")
        for key, lab, mk in (("orig_us", "original kernel", "o"), ("row_us", "row-optimized", "s"),
                             ("par_us", "parallel (3 thr)", "^"), ("ray_us", "ray casting", "x")):
            ax[0].loglog(N, [r[key] for r in rows], mk + "-", label=lab)
        ax[0].set_xlabel("grid cells N"); ax[0].set_ylabel("time [us]"); ax[0].legend(fontsize=7)
        ax[1].semilogx(sz.astype(float) ** 2, rr / rv, "k--", lw=1, label="authors (Samples)")
        ax[1].semilogx(N, [r["ray_over_orig"] for r in rows], "o-", label="ray / original")
        ax[1].semilogx(N, [r["ray_over_best"] for r in rows], "^-", label="ray / best optimised")
        ax[1].set_xlabel("grid cells N"); ax[1].set_ylabel("speedup vs ray casting")
        ax[1].legend(fontsize=7)
        fig.tight_layout()
        fig.savefig(os.path.join(OUT, "grid_series.png"), dpi=120)
    except Exception as e:  # plotting is optional
        print(f"[series] plot skipped: {e}")

    print(f"[series] kernels bitwise-equal on all sizes: {all_exact}")
    sys.exit(0 if all_exact else 1)


if __name__ == "__main__":
    main()
