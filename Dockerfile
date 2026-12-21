#### Headless, CPU-only replication image for "An Efficient Solution to the 2D Visibility
#### Problem in Cartesian Grid Maps and its Application in Heuristic Path Planning" (ICRA 2024).
####
#### Ubuntu 24.04 (GCC 13, CMake 3.28, SFML 2.6, OpenMP) + GNU Octave 8.4 (for the paper's
#### MATLAB A* comparison script) + Python3/NumPy/Matplotlib (config generation, grid A*
#### baselines, plots). SFML is only used for sf::Image load/save (no window), so no X server.
#### NOTE: the upstream CMakeLists uses -march=native; the image is tuned for the build host CPU.
####
#### Build (from the repository root):
####   docker build --progress=plain -t osrr/ibrahimsquared__visibility-heuristic-path-planner:demo .
####
#### Run the full headless demo (~5-10 min on 3 cores; prints "[demo] RESULT: PASS|FAIL"):
####   mkdir -p out && docker run --rm --name osrr_vhpp --cpus=3 -e OMP_NUM_THREADS=3 \
####     -v "$PWD/out:/out" osrr/ibrahimsquared__visibility-heuristic-path-planner:demo
####   Steps (docker/run_demo.sh): ctest regression; `benchmark` on benchmarks/planner_1000.config
####   (3 kernels timed, bitwise-equality check, raycasting); `solve` on planner_1000.config;
####   visibility time vs. grid size for all 3 kernels + raycasting (docker/grid_series.py);
####   planner on the bundled maze/lab images vs. grid A* baselines (docker/maze_eval.py);
####   paper's MATLAB f_comparison_to_a_star.m (10 random 100x100 maps) under Octave
####   (docker/octave/). Results (CSV, PNG, logs) are copied to /out.
#### PASS requires every planner repetition to reach the goal; the strict Bresenham collision
#### check of the planner segments is reported separately (informative, not a pass criterion).
#### Options: -e DEMO_SKIP_OCTAVE=1, -e DEMO_MAX_GRID=2000 (largest grid in the size series).
####
#### Interactive shell:
####   docker run --rm -it --name osrr_vhpp_sh --cpus=3 osrr/ibrahimsquared__visibility-heuristic-path-planner:demo bash
####   # cd /opt/vhpp && ./visibility_heuristic_planner benchmark benchmarks/planner_1000.config
FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake libsfml-dev \
        python3 python3-numpy python3-matplotlib python3-pil \
        octave \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt/vhpp
COPY . /opt/vhpp
RUN rm -rf build output visibility_heuristic_planner \
    && cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build build -j3 \
    && mkdir -p output

ENV OMP_NUM_THREADS=3 MPLBACKEND=Agg
CMD ["bash", "/opt/vhpp/docker/run_demo.sh"]
