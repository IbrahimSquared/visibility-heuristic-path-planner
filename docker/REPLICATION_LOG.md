---
venue: ICRA
year: 2024
repo: IbrahimSquared__visibility-heuristic-path-planner
url: https://github.com/IbrahimSquared/visibility-heuristic-path-planner
commit: f4ab3d9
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
result_detail: "ctest 1/1; kernels bitwise-equal on all 8 grids; raycasting/original kernel 92x at 1000^2, 472x at 5000^2 (paper ~100x, ~400x), 100^2 in 22 us (paper 18 us); planner_1000 18-21 ms, len 1383.5 (README ~20 ms); 7/7 maps solved, 12-30% longer than Theta*; Octave: 10 maps, 1.06x A* length, 3.2x faster"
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
(about 4 min on 3 cores) runs these steps and prints `[demo] RESULT: PASS`:

- the CTest regression;
- the upstream `benchmark` on `benchmarks/planner_1000.config` (three kernels, bitwise-equality check, raycasting);
- the planner on the same config;
- a visibility-time-vs-grid-size series (paper Fig. 2) for the original kernel and both optimised kernels plus raycasting, compared with the authors' raw Fig. 2 data in `Samples/benchmark_results.txt`;
- the planner on all 7 bundled map images against A* (8-connected) and Theta* baselines;
- the paper's MATLAB visibility-planner-vs-A* script (`MATLAB_code/f_comparison_to_a_star.m`), run unmodified under GNU Octave with no-op plotting stubs.

The paper's numbers are reproduced within the expected hardware spread:

- **100x100 grid:** 22 µs with the original kernel. The paper reports about 18 µs on an i9-13980HX.
- **Speedup over raycasting:** 92x on an empty 1000x1000 grid and 472x on a 5000x5000 grid. The paper reports about 100x and up to 400x.
- **322x322 maze solved in 11 ms.** The paper reports 51 ms on an i7-9750H with the older code.
- **HEAD optimisations:** the newer kernels match the original bit for bit. On 3 threads they are 1.3-3.7x (row-optimised) and 2.8-10.7x (parallel) faster.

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
- The git history is a single squashed commit (f4ab3d9, 2026-07-31), so the paper-era planner (heap-based candidate selection) is not available. Only the paper-era visibility kernel is (`computeVisibility_original`).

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
   - It counts occupied cells on each segment's Bresenham line.
   - It computes 8-connected A* (octile) and Theta* (any-angle, Bresenham line of sight) on the same free mask (red == 255).
   - **First run:** every planner path was flagged "not collision-free". On inspection, each segment grazes about 2-3 wall cells at corners.
   - **Cause:** at threshold 0.2 the diffusive transport-PDE visibility "sees" slightly around corners. At threshold 0.5 only 7 of 29 maze_1 segments touch a wall cell, each by one cell, but 5 of 7 maps then exceed `max_iter` ("Try lowering visibility threshold").
   - I kept 0.2 (the paper's setting) and now report the grazing as a metric rather than a failure.
   - Also fixed my own `os.replace` across the bind mount (`EXDEV`) by switching to `shutil.copyfile`.
6. Octave: `f_comparison_to_a_star.m` runs unmodified under Octave 8.4 once the graphics functions are shadowed by no-op stubs (`docker/octave/stubs/`: `clf`, `mesh`, `plot3`, `line`, `set`, `gca`, `axis`, `view`, `pause`, `msgbox`, ...).
   - `rng(rngstate)` accepts the MATLAB twister state from `rnd_1.mat`, but Octave's `randi` maps the stream differently. The 10 random maps are therefore deterministic but not the same as the authors' MATLAB maps.
7. Full demo run, `--cpus=3`, `OMP_NUM_THREADS=3`: PASS in 3m43s, host load 8.7 → 21. A rebuilt image re-ran as PASS in 4m24s at host load 26-28, with slower timings. The numbers below are from the first run.

## Result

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

- **Fig. 2 (time vs. grid size):** the original kernel's linear scaling and speedup over raycasting match the authors' own data. Our ratios are 21/28/41/87/92/273/472x against the authors' 17/29/37/73/135/185/382x at similar sizes. Absolute times are 1.1-1.8x the authors' (an i9-13980HX, against our loaded i7-11700KF).
- **Maze:** the 322x322 maze_1 is solved in 11 ms with the HEAD planner; the paper reports 51 ms with the older code on an i7-9750H.
- **Path quality:** the paths are 12-30% longer than Theta* and 6% longer than the bundled MATLAB A* (connecting distance 4) on the random 100x100 maps. This is consistent with the paper's statement that the planner is distance-suboptimal.

Outputs: `ctest.log`, `benchmark_planner_1000.log`, `planner_1000_{visibility,raycasting,path}.png`, `grid_series.csv`/`.png`, `authors_fig2_data.csv`, `maze_results.csv`, `path_<map>.png`, `solve_<map>.log` and `octave_f_comparison.log`. All are written to the `/out` mount.

## How to reproduce

```sh
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/IbrahimSquared__visibility-heuristic-path-planner.git
cd IbrahimSquared__visibility-heuristic-path-planner
docker build --progress=plain -t osrr/ibrahimsquared__visibility-heuristic-path-planner:demo .
mkdir -p out
docker run --rm --name osrr_vhpp --cpus=3 -e OMP_NUM_THREADS=3 -v "$PWD/out:/out" \
  osrr/ibrahimsquared__visibility-heuristic-path-planner:demo
# about 4-5 min; ends with "[demo] RESULT: PASS". Faster variant (skips the 2000^2/5000^2 raycasting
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
  - **Planner:** the paper-era version (with the heap) is not in the history, so all planner timings are for the HEAD planner (parallel kernel plus O(N) candidate scan).
  - **Equality:** the optimised kernels gave bitwise-identical fields on every grid tested (the planner_1000 obstacle map and 7 empty grids).
- **Visibility threshold:** at the paper's maze threshold of 0.2, the soft (diffusive) visibility lets the planner place waypoints whose straight connecting segments clip wall corners by 1-3 cells on a strict Bresenham check (0/7 maps strictly collision-free). At 0.5 the clipping almost disappears (7 single cells on maze_1), but 5 of 7 maps then hit `max_iter=1000` without a solution. This is a property of the method's thresholded visibility rather than a build problem; the upstream regression test (a simple two-wall map) does check collision-free segments and passes.
- **Baselines:** A* and Theta* are my own Python implementations on the same free mask (no corner cutting). Theta* is near-optimal but not exactly optimal for any-angle paths, so the gap figures are approximate. The paper itself reports no A*/Theta* table.
- **Start/goal points:** for maze_2..6 and the lab map I chose them myself (the paper gives coordinates only implicitly, in figures).
- **Octave:** the MATLAB A* comparison runs unmodified under Octave, but Octave's `randi` differs from MATLAB's, so the 10 random maps differ from the authors' (the seed file is MATLAB-specific). The authors did not publish numbers for this script. MATLAB plotting was replaced by no-op stubs; the other MATLAB demos (figures a-e) were not run.
- **`benchmark-series`:** the upstream mode (60 sizes up to 5000^2, about 1-2 min of raycasting per large size) was not run as-is; `grid_series.py` covers the same range with 7 sizes and all three kernels.
