---
venue: ICRA
year: 2024
repo: IbrahimSquared__visibility-heuristic-path-planner
url: https://github.com/IbrahimSquared/visibility-heuristic-path-planner
commit: 07fc92a
paper: An Efficient Solution to the 2D Visibility Problem in Cartesian Grid Maps and its Application in Heuristic Path Planning
languages: C++, MATLAB
ros: none
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_demo.sh, docker/grid_series.py, docker/maze_eval.py, docker/octave/run_f_comparison.m, docker/octave/stubs/*.m
base_image: ubuntu:24.04
gpu_required: "no"
data: bundled (maze/lab PNG maps, benchmark configs, the authors' Fig. 2 raw data, MATLAB rnd seeds)
demo: "ctest; 3-kernel benchmark with bitwise-equality check and planner on planner_1000.config; visibility time vs. grid size 50..5000 for all kernels + raycasting; planner on 7 bundled maps vs. A*/Theta*; paper's MATLAB A* comparison under Octave"
run_command: docker build -t osrr/ibrahimsquared__visibility-heuristic-path-planner:demo . && docker run --rm --cpus=3 -e OMP_NUM_THREADS=3 -v $PWD/out:/out osrr/ibrahimsquared__visibility-heuristic-path-planner:demo
result: success
result_detail: "ctest 1/1; the 3 visibility kernels bitwise-equal on all 8 grids; raycasting (timing baseline) / original kernel 125x at 1000^2, 394x at 5000^2 (paper ~100x, ~400x), 100^2 in 22 us (paper 18 us); planner_1000 16-18 ms, len 1383.5, goal reached 5/5 (README ~20 ms); 7 maps: goal reached 7/7 (every repetition), strict Bresenham collision check 0/7, 12-30% longer than Theta*; Octave: 10 maps, 1.06x A* length, 3.1x faster"
fixes: none to the code; headless no-op Octave stubs for the MATLAB plotting calls; Python start/goal picking, A*/Theta* baselines and path checks written for the evaluation
image_size: 1.55 GB
build_minutes: 1.5
work_minutes: 25
date: "2026-12-07"
---

## Summary

The C++ implementation (CMake, C++20, OpenMP, SFML used only for `sf::Image` load/save)
builds cleanly on Ubuntu 24.04 (GCC 13, SFML 2.6) with no source changes, and runs headless.
Every PNG is written with `sf::Image::saveToFile`, so no window is opened. One `docker run`
(about 3-4 min on 3 cores) runs these steps and prints `[demo] RESULT: PASS`:

- the CTest regression;
- the upstream `benchmark` on `benchmarks/planner_1000.config` (three visibility kernels with a bitwise-equality check of the two optimised kernels against the original one, plus raycasting as a separate timing baseline);
- the planner on the same config (5 repetitions, every one must reach the goal);
- a visibility-time-vs-grid-size series (paper Fig. 2) for the original kernel and both optimised kernels plus raycasting, compared with the authors' raw Fig. 2 data in `Samples/benchmark_results.txt`;
- the planner on all 7 bundled map images against A* (8-connected) and Theta* baselines. Two results are reported separately: the goal is reached on 7/7 maps (in every repetition; this is the pass criterion), and the strict Bresenham collision check of the planner's straight segments passes on 0/7 maps (informative; see Limitations);
- the paper's MATLAB visibility-planner-vs-A* script (`MATLAB_code/f_comparison_to_a_star.m`), run unmodified under GNU Octave with no-op plotting stubs.

The paper's numbers are reproduced within the expected hardware spread:

- **100x100 grid:** 22 µs with the original kernel. The paper reports about 18 µs on an i9-13980HX.
- **Speedup over raycasting:** 125x on an empty 1000x1000 grid and 394x on a 5000x5000 grid (original kernel). The paper reports about 100x and up to 400x.
- **322x322 maze solved in 11 ms.** The paper reports 51 ms on an i7-9750H with the older code.
- **HEAD optimisations:** the two newer visibility kernels match the original kernel bit for bit (raycasting is only a timing baseline and is not part of the equality check). From 100x100 to 5000x5000, on 3 threads, they are 1.0-3.9x (row-optimised) and 2.8-10.4x (parallel) faster.

## Repository

- `src/visibilityBasedSolver.cpp`: three visibility kernels.
  - `computeVisibility_original` is the paper-era nested-loop upwind sweep.
  - `_rowOptimizedSerial` and `_parallelSections` (OpenMP, quadrant-parallel) were added at HEAD (2026-07, after the paper).
  - The planner (`solve`) uses the parallel kernel and an O(N) best-candidate scan.
  - Also contains the `benchmark` and `benchmark-series` modes and the image/text outputs.
- `tests/solver_regression.cpp` (CTest): kernel parity, tie-breaking, determinism, endpoints and collision-free segments on a two-wall map.
- `benchmarks/planner_1000.config`: the README's 1000x1000 planner benchmark (README: 88 ms → 20 ms on an i9-13980HX).
- `config/settings.config`; `images/` (6 mazes and a lab map).
- `Samples/`: paper figures, plus `benchmark_results.txt`, the authors' raw Fig. 2 data (20 repetitions x 60 log-spaced sizes from 50 to 5000).
- `MATLAB_code/`: the paper's MATLAB demos (a..f), the bundled `ASTARPATH` A* (MathWorks File Exchange), `rnd_1.mat` and `rnd_2.mat` seeds.
- `interface.m`: plots the C++ outputs in MATLAB.
- Git history: the repository has the full history (148 commits up to f4ab3d9, from 2023-02-22). The original replication used a shallow clone and wrongly stated that the history was a single squashed commit. The paper-era planner, with heap-based candidate selection (`std::priority_queue<Node> heap_`, the next light source taken from `heap_->top()` in `solve()`), is available in commit 054695e (2024-03-19, "update .gitignore"). In `solve()` it was replaced by an O(N) best-candidate scan in commit 79aae85 (2026-01-26, "add a faster solver"). The paper-era visibility kernel is also kept at HEAD as `computeVisibility_original`. The 054695e planner was not built or timed in this replication.

## Steps

1. Read the README, CMakeLists, main, solver, parser and the MATLAB scripts, and extracted the paper text (arXiv 2403.06494 v3).
   - **The paper's quantitative claims:** 100x100 in about 18 µs (i9-13980HX); up to 100x faster than raycasting on an empty 1000x1000 grid and up to 400x on a 5000x5000 one (Fig. 2: 60 sizes x 20 repetitions); 322x322 maze in 51 ms (i7-9750H).
   - **What the paper does not have:** no A*/Theta* table. It only states that the planner is distance-suboptimal compared with any-angle planners. The repository's `f_comparison_to_a_star.m` is the A* comparison.
2. Wrote the `Dockerfile` (Ubuntu 24.04: build-essential, cmake, libsfml-dev, python3-numpy/matplotlib/pil, octave). The build uses `cmake --build -j3` and finished first try (about 1.5 min, mostly apt). It reported `OpenMP acceleration enabled` and no warnings in the project code.
   - `-march=native` is upstream, so the binary is tuned to the build host (i7-11700KF).
3. First container test: `ctest` 1/1 passed; `benchmark` on planner_1000 showed EXACT for both optimised kernels; `solve` took 19.8 ms with path length 1383.5. This matches the README's "~20 ms".
4. Wrote `docker/grid_series.py`. It generates empty n x n configs (n = 50, 100, 200, 500, 1000, 2000, 5000; light source at the centre, as in `benchmarkSeries()`).
   - Each config is run through the upstream `benchmark` mode, which times all three kernels (warm-up plus one timed run) and raycasting and checks bitwise equality. The script takes medians over 20/5/1 repetitions.
   - It averages the authors' Samples data and plots both (`grid_series.png`).
   - I used `benchmark` rather than `benchmark-series` because `benchmark-series` times only the parallel kernel.
5. Wrote `docker/maze_eval.py`. It runs `solve` (mode=2, threshold 0.2 as in the paper's maze experiment, `max_iter=1000`) on all 7 images.
   - **Start/goal:** maze_1 uses the MATLAB `d_sample_planner_solving_maze.m` points, converted to the C++ bottom-left convention. The other maps use free pixels nearest the bottom/top centre (mazes) or opposite corners (maze_6, lab), inside the largest free component.
   - It reconstructs the path from `cameFrom.txt` and `lightSources.txt`; the recomputed length equals the printed one.
   - It counts occupied cells on each segment's Bresenham line (and, since the review update, diagonal steps that squeeze between two diagonally touching occupied cells).
   - It computes 8-connected A* (octile, no corner cutting) and Theta* (any-angle; line of sight = Bresenham line through free cells with no corner cutting, since the review update) on the same free mask (red == 255).
   - **First run:** every planner path was flagged "not collision-free". On inspection, each segment grazes about 2-3 wall cells at corners.
   - **Cause:** at threshold 0.2 the diffusive transport-PDE visibility "sees" slightly around corners. At threshold 0.5 only 7 of 29 maze_1 segments touch a wall cell, each by one cell, but 5 of 7 maps then exceed `max_iter` ("Try lowering visibility threshold").
   - I kept 0.2 (the paper's setting) and now report the grazing as a metric rather than a failure.
   - Also fixed my own `os.replace` across the bind mount (`EXDEV`) by switching to `shutil.copyfile`.
6. Octave: `f_comparison_to_a_star.m` runs unmodified under Octave 8.4 once the graphics functions are shadowed by no-op stubs (`docker/octave/stubs/`: `clf`, `mesh`, `plot3`, `line`, `set`, `gca`, `axis`, `view`, `pause`, `msgbox`, ...).
   - `rng(rngstate)` accepts the MATLAB twister state from `rnd_1.mat`, but Octave's `randi` maps the stream differently. The 10 random maps are therefore deterministic but not the same as the authors' MATLAB maps.
7. Full demo run, `--cpus=3`, `OMP_NUM_THREADS=3`: PASS in 3m43s, host load 8.7 → 21. A rebuilt image re-ran as PASS in 4m24s at host load 26-28, with slower timings. The numbers below are from the first run.

## Result

This section is the first run (2026-12-07, upstream f4ab3d9, before the review changes). The rerun after the review, which the Summary numbers above come from, is in the last section.

Host: i7-11700KF, container limited to 3 CPUs. Load average 8.7-21 during the run (the host is shared).

```
[demo] host: 3 visible CPUs, OMP_NUM_THREADS=3, load: 8.65 9.36 9.85
1/1 Test #1: solver_regression ................   Passed
================ Visibility kernel benchmark ================   (planner_1000.config, 29.2% occupied)
Original              4181          1             baseline
Row-optimized (serial)2496          1.67508       EXACT
Parallel (sections)   2193          1.90652       EXACT
Raycasting computation time in us: 302550us
[solve planner_1000] Execution time in us: 20653 / 42724 / 18332 / 18003 / 17584 ; Path length: 1383.5
[series] 50x50: original 5 us, row-opt 4 us, parallel 3 us, raycasting 105 us -> ray/original 21.0x
[series] 100x100: original 22 us, row-opt 21 us, parallel 8 us, raycasting 619 us -> ray/original 28.1x
[series] 200x200: original 97 us, row-opt 91 us, parallel 28 us, raycasting 4010 us -> ray/original 41.3x
[series] 500x500: original 764 us, row-opt 600 us, parallel 153 us, raycasting 66635 us -> ray/original 87.2x
[series] 1000x1000: original 5163 us, row-opt 3350 us, parallel 910 us, raycasting 477200 us -> ray/original 92.4x, ray/best 524x
[series] 2000x2000: original 19023 us, row-opt 12940 us, parallel 3711 us, raycasting 5185930 us -> ray/original 272.6x
[series] 5000x5000: original 264554 us, row-opt 71447 us, parallel 24706 us, raycasting 124759721 us -> ray/original 471.6x, ray/best 5050x
[series] kernels bitwise-equal on all sizes: True
authors' Samples data: 101^2 16 us (ratio 28.9x), 481^2 486 us (73x), 971^2 1966 us (135x), 5000^2 148740 us / 56.8 s (382x)
[maze] 7/7 maps solved (path start->goal found); strictly collision-free (Bresenham): 0/7
[octave] path length visibility mean/min/max: 142.55 127.40 159.63
[octave] path length A* (CD=4) mean/min/max:  134.87 127.38 139.33
[octave] time visibility [s] mean/min/max:     1.1199 0.2355 2.2135
[octave] time A* [s] mean/min/max:             3.6141 1.0374 6.3520
[octave] per-map length ratio visibility/A*: [1.01 1.03 1 1.13 1.15 1.01 1.08 1.02 1.1 1.04]
[demo] load at end: 21.24 12.90 10.95
[demo] RESULT: PASS
```

Planner on the bundled maps (threshold 0.2, median of 5 solves; second run at host load about 26):

Goal reached on 7/7 maps; strict Bresenham collision check passed on 0/7 maps (this table is from the original run; see the update section at the end for the current numbers).

| map | size | vis. planner length | solve ms | waypoints | A* 8-conn | Theta* | gap vs Theta* | segments touching walls (cells) |
|---|---|---|---|---|---|---|---|---|
| maze_1 | 322x322 | 770.5 | 11.0 | 28 | 689.1 | 664.0 | +16.0% | 28/29 (72) |
| maze_2 | 322x322 | 2175.6 | 51.1 | 71 | 1986.4 | 1896.2 | +14.7% | 71/72 (190) |
| maze_3 | 322x322 | 1912.0 | 49.7 | 63 | 1611.8 | 1553.1 | +23.1% | 63/64 (181) |
| maze_4 | 322x322 | 1429.1 | 12.3 | 43 | 1320.0 | 1272.9 | +12.3% | 43/44 (115) |
| maze_5 | 242x322 | 1333.0 | 7.3 | 40 | 1184.5 | 1136.7 | +17.3% | 40/41 (108) |
| maze_6 | 690x402 | 2565.0 | 142.9 | 84 | 2219.4 | 2135.7 | +20.1% | 84/85 (252) |
| lab | 893x646 | 1352.5 | 73.3 | 10 | 1090.2 | 1036.3 | +30.5% | 10/11 (22) |

Comparison with the paper:

- **Fig. 2 (time vs. grid size):** the original kernel's linear scaling and speedup over raycasting match the authors' own data. Our first-run ratios are 21/28/41/87/92/273/472x (rerun: 26/28/41/83/125/169/394x) against the authors' 17/29/37/73/135/185/382x at similar sizes. Absolute times are 1.1-1.8x the authors' (an i9-13980HX, against our loaded i7-11700KF).
- **Maze:** the 322x322 maze_1 is solved in 11 ms with the HEAD planner; the paper reports 51 ms with the older code on an i7-9750H.
- **Path quality:** the paths are 12-30% longer than Theta* and 6% longer than the bundled MATLAB A* (connecting distance 4) on the random 100x100 maps. This is consistent with the paper's statement that the planner is distance-suboptimal.

Outputs: `ctest.log`, `benchmark_planner_1000.log`, `planner_1000_{visibility,raycasting,path}.png`, `grid_series.csv`/`.png`, `authors_fig2_data.csv`, `maze_results.csv`, `path_<map>.png`, `solve_<map>.log` and `octave_f_comparison.log`. All are written to the `/out` mount.

## How to reproduce

```sh
git clone -b osrr-docker https://github.com/OpenSourceRoboticsRepos/IbrahimSquared__visibility-heuristic-path-planner.git
cd IbrahimSquared__visibility-heuristic-path-planner
docker build --progress=plain -t osrr/ibrahimsquared__visibility-heuristic-path-planner:demo .
mkdir -p out
docker run --rm --name osrr_vhpp --cpus=3 -e OMP_NUM_THREADS=3 -v "$PWD/out:/out" \
  osrr/ibrahimsquared__visibility-heuristic-path-planner:demo
# about 3-5 min; ends with "[demo] RESULT: PASS". Faster variant (skips the 2000^2/5000^2 raycasting
# runs, ~2.5 min of the total, and Octave): -e DEMO_MAX_GRID=1000 -e DEMO_SKIP_OCTAVE=1
# Single commands:
docker run --rm --cpus=3 osrr/ibrahimsquared__visibility-heuristic-path-planner:demo \
  bash -c 'cd /opt/vhpp && ./visibility_heuristic_planner benchmark benchmarks/planner_1000.config'
```

No data download is needed; everything is bundled. CPU only, no GPU or display.

## Limitations / notes

- **Timings vary:** they come from a shared host (load 8-28) with a 3-CPU container limit. The second run, at load 26, measured planner_1000 at 30-60 ms and 1000^2 raycasting at 1.03 s. The parallel kernel's gain depends on free cores; at small grids the timed runs are single shots inside `benchmark` (I report medians of repeated process runs). The binary is built with `-march=native`, so rebuild the image on a different CPU.
- **Original vs. optimised:**
  - **Original kernel:** the paper-era `computeVisibility_original` is still in HEAD and is what the Fig. 2 comparison uses.
  - **Planner:** all planner timings are for the HEAD planner (parallel kernel plus O(N) candidate scan). The paper-era heap-based planner is in commit 054695e but was not built or timed here.
  - **Equality:** the two optimised visibility kernels gave fields bitwise-identical to the original kernel on every grid tested (the planner_1000 obstacle map and 7 empty grids). Raycasting is a separate timing baseline and is not compared for equality.
- **Visibility threshold:** at the paper's maze threshold of 0.2, the soft (diffusive) visibility lets the planner place waypoints whose straight connecting segments clip wall corners by 1-3 cells on a strict Bresenham check (0/7 maps strictly collision-free). At 0.5 the clipping almost disappears (7 single cells on maze_1), but 5 of 7 maps then hit `max_iter=1000` without a solution. The goal is still reached on 7/7 maps; the two counts are reported separately. This is a property of the method's thresholded visibility rather than a build problem; the upstream regression test (a simple two-wall map) does check collision-free segments and passes.
- **Baselines:** A* and Theta* are my own Python implementations on the same free mask (no corner cutting: a diagonal move or line-of-sight step may not pass between two diagonally touching blocked cells). Theta* is near-optimal but not exactly optimal for any-angle paths, so the gap figures are approximate. The paper itself reports no A*/Theta* table.
- **Start/goal points:** for maze_2..6 and the lab map I chose them myself (the paper gives coordinates only implicitly, in figures).
- **Octave:** the MATLAB A* comparison runs unmodified under Octave, but Octave's `randi` differs from MATLAB's, so the 10 random maps differ from the authors' (the seed file is MATLAB-specific). The authors did not publish numbers for this script. MATLAB plotting was replaced by no-op stubs; the other MATLAB demos (figures a-e) were not run.
- **`benchmark-series`:** the upstream mode (60 sizes up to 5000^2, about 1-2 min of raycasting per large size) was not run as-is; `grid_series.py` covers the same range with 7 sizes and all three kernels.

## Update after review (2026-12-12)

Changes made after the maintainer's review of the pull request:

- **Goal reached vs. strict collision check.** `docker/maze_eval.py` and `docker/run_demo.sh` now report the two separately: "goal reached" (the pass criterion) and "strict Bresenham collision check passed" (informative). The demo summary prints both counts.
- **Theta\* line of sight.** The line of sight in `docker/maze_eval.py` (`bresenham_check` / `los`) now rejects a diagonal Bresenham step whose two orthogonal neighbours are both blocked, as for the 8-connected A* moves. On the lab map, the old Theta\* path used the segment (546,299)->(590,328) (bottom-left coordinates), which passes between the blocked cells (590,327) and (589,328) at the step from (589,327). This segment is now rejected in both directions. Theta\* on the lab map changes from 1036.35 to 1036.40; the other six maps are unchanged to 0.1. Every Theta\* path is now checked against the same strict test (all 7 pass). The strict check of the planner segments also counts these corner squeezes (2-14 per map, in addition to the occupied cells).
- **Every repetition checked.** In `docker/run_demo.sh`, each of the 5 `solve` runs on planner_1000 must exit 0, print an execution time and a path length, and not hit `max_iter`; all 5 must give the same length. In `docker/maze_eval.py`, each of the 5 repetitions per map is checked the same way, and its path is reconstructed and must run from start to goal. Any failed repetition fails the step and the demo. `docker/grid_series.py` also checks the exit code of every `benchmark` run. Tested by injecting a failure in a middle repetition (planner_1000 repetition 3, maze_3 repetition 2): the demo reported FAIL in both cases, although the last repetition succeeded.
- **Bitwise equality.** It applies to the three visibility kernels only; raycasting is a separate timing baseline. The wording above was corrected.
- **Git history.** Corrected above: the full history is available, and the paper-era heap-based planner is in commit 054695e.
- The branch now includes upstream main 07fc92a (README quick start, CITATION.cff). The image was rebuilt and the demo rerun on the merged tree.

Rerun (upstream 07fc92a plus these files; `--cpus=3`, `OMP_NUM_THREADS=3`, i7-11700KF, host load 0.8-1.9; PASS in 2m50s):

```
1/1 Test #1: solver_regression ................   Passed
Original              3785          1             baseline
Row-optimized (serial)2195          1.72437       EXACT
Parallel (sections)   2024          1.87006       EXACT
Raycasting computation time in us: 250683us
[demo] solve planner_1000: goal reached in 5/5 repetitions, distinct path lengths: 1   (16335-17998 us, length 1383.5)
[series] 50x50: original 4 us, row-opt 4 us, parallel 3 us, raycasting 104 us -> ray/original 26.1x
[series] 100x100: original 22 us, row-opt 22 us, parallel 8 us, raycasting 628 us -> ray/original 27.9x
[series] 200x200: original 94 us, row-opt 86 us, parallel 27 us, raycasting 3852 us -> ray/original 41.0x
[series] 500x500: original 626 us, row-opt 538 us, parallel 148 us, raycasting 51852 us -> ray/original 82.8x
[series] 1000x1000: original 3024 us, row-opt 2308 us, parallel 628 us, raycasting 379014 us -> ray/original 125.3x, ray/best 603.5x
[series] 2000x2000: original 17724 us, row-opt 9596 us, parallel 3477 us, raycasting 2991372 us -> ray/original 168.8x
[series] 5000x5000: original 232148 us, row-opt 58811 us, parallel 22402 us, raycasting 91411438 us -> ray/original 393.8x, ray/best 4080.5x
[series] kernels bitwise-equal on all sizes: True
[maze] goal reached (all 5 repetitions): 7/7 maps
[maze] strict Bresenham collision check passed (no occupied cell, no corner squeeze): 0/7 maps (informative, not a pass/fail criterion)
[octave] path length visibility mean/min/max: 142.55 127.40 159.63
[octave] path length A* (CD=4) mean/min/max:  134.87 127.38 139.33
[octave] time visibility [s] mean/min/max:     0.8939 0.1948 1.6934
[octave] time A* [s] mean/min/max:             2.7966 0.8122 4.2986
[octave] maps: 10, A* failures (nan): 0
[demo] RESULT: PASS
```

| map | size | goal reached | vis. planner length | solve ms | A* 8-conn | Theta* | gap vs Theta* | strict check: segments failing (occupied cells, corner squeezes) |
|---|---|---|---|---|---|---|---|---|
| maze_1 | 322x322 | 5/5 | 770.5 | 11.2 | 689.1 | 664.0 | +16.0% | 28/29 (72, 2) |
| maze_2 | 322x322 | 5/5 | 2175.6 | 35.0 | 1986.4 | 1896.2 | +14.7% | 71/72 (190, 8) |
| maze_3 | 322x322 | 5/5 | 1912.0 | 23.9 | 1611.8 | 1553.1 | +23.1% | 63/64 (181, 9) |
| maze_4 | 322x322 | 5/5 | 1429.1 | 12.3 | 1320.0 | 1272.9 | +12.3% | 43/44 (115, 5) |
| maze_5 | 242x322 | 5/5 | 1333.0 | 7.6 | 1184.5 | 1136.7 | +17.3% | 40/41 (108, 4) |
| maze_6 | 690x402 | 5/5 | 2565.0 | 98.6 | 2219.4 | 2135.7 | +20.1% | 84/85 (252, 14) |
| lab | 893x646 | 5/5 | 1352.5 | 41.7 | 1090.2 | 1036.4 | +30.5% | 10/11 (22, 2) |

On the lightly loaded host the timings are lower than in the first run. The raycasting/original ratio is now 26/28/41/83/125/169/394x (authors' data: 17/29/37/73/135/185/382x), and the original kernel's absolute times are 0.8-1.6x the authors'. The planner path lengths, A* lengths and Octave lengths are unchanged.
