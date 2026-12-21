#!/usr/bin/env bash
# Headless replication demo for visibility-heuristic-path-planner (see Dockerfile header).
# Prints "[demo] RESULT: PASS|FAIL" and exits 0|1. Results go to $OUT (default /out).
set -u
REPO=/opt/vhpp
OUT=${OUT:-/out}
mkdir -p "$OUT" "$REPO/output"
cd "$REPO"
fails=()
log() { echo "[demo] $*"; }

log "host: $(nproc) visible CPUs, OMP_NUM_THREADS=${OMP_NUM_THREADS:-unset}, load: $(cut -d' ' -f1-3 /proc/loadavg)"

log "1/6 CTest regression (kernel parity, tie-breaking, determinism, endpoints, collision-free)"
ctest --test-dir build --output-on-failure 2>&1 | tee "$OUT/ctest.log" | tail -3
grep -q "100% tests passed" "$OUT/ctest.log" || fails+=(ctest)

log "2/6 benchmark on benchmarks/planner_1000.config (3 kernels, bitwise equality, raycasting)"
./visibility_heuristic_planner benchmark benchmarks/planner_1000.config > "$OUT/benchmark_planner_1000.log" 2>&1 \
  || fails+=(benchmark_exit)
sed -n '/Visibility kernel benchmark/,$p' "$OUT/benchmark_planner_1000.log"
# bitwise equality is checked for the two optimised kernels against the original one
[ "$(grep -c 'EXACT' "$OUT/benchmark_planner_1000.log")" -eq 2 ] || fails+=(benchmark_exact)
cp output/standAloneVisibility.png "$OUT/planner_1000_visibility.png" 2>/dev/null
cp output/rayCastingVisibility.png "$OUT/planner_1000_raycasting.png" 2>/dev/null

log "3/6 solve on benchmarks/planner_1000.config (README: ~20 ms planner loop on i9-13980HX)"
# Every repetition is checked (exit code, no max_iter, execution time and path length
# printed, same length every time); any failed repetition fails this step.
: > "$OUT/solve_planner_1000.log"
solve_ok=0; solve_reps=5; lens=()
for i in $(seq 1 $solve_reps); do
  rep_log=$(./visibility_heuristic_planner solve benchmarks/planner_1000.config 2>&1); rc=$?
  { echo "===== repetition $i/$solve_reps (exit $rc)"; echo "$rep_log"; } >> "$OUT/solve_planner_1000.log"
  t=$(echo "$rep_log" | grep -o 'Execution time in us: [0-9]*')
  len=$(echo "$rep_log" | grep -o 'Path length: [0-9.eE+-]*')
  if [ $rc -eq 0 ] && [ -n "$t" ] && [ -n "$len" ] \
     && ! echo "$rep_log" | grep -q -e 'Max iters hit' -e 'No valid next light-source'; then
    solve_ok=$((solve_ok + 1)); lens+=("$len")
    echo "  repetition $i: OK, $t us, $len"
  else
    echo "  repetition $i: FAILED (exit $rc)"
  fi
done
n_len=$(printf '%s\n' "${lens[@]}" | sort -u | grep -c .)
log "solve planner_1000: goal reached in $solve_ok/$solve_reps repetitions, distinct path lengths: $n_len"
[ "$solve_ok" -eq "$solve_reps" ] && [ "$n_len" -eq 1 ] || fails+=(solve_planner_1000)
cp output/ResultingPath.png "$OUT/planner_1000_path.png" 2>/dev/null
cp output/lightSources.txt "$OUT/planner_1000_lightSources.txt" 2>/dev/null

log "4/6 visibility time vs. grid size (paper Fig. 2), all kernels + raycasting"
python3 docker/grid_series.py "$REPO" "$OUT" || fails+=(grid_series)

log "5/6 planner on bundled maze/lab images vs. A* (8-conn) and Theta* baselines"
log "    (PASS needs the goal reached in every repetition; the strict Bresenham collision check is reported separately)"
python3 docker/maze_eval.py "$REPO" "$OUT" 2>&1 | tee "$OUT/maze_eval.log"
[ "${PIPESTATUS[0]}" -eq 0 ] || fails+=(maze_eval)

if [ "${DEMO_SKIP_OCTAVE:-0}" = 1 ]; then
  log "6/6 Octave A* comparison skipped (DEMO_SKIP_OCTAVE=1)"
else
  log "6/6 paper's MATLAB f_comparison_to_a_star.m under GNU Octave (headless stubs)"
  VHPP_REPO=$REPO timeout 1800 octave-cli --no-gui -q docker/octave/run_f_comparison.m \
      > "$OUT/octave_f_comparison.log" 2>&1
  grep '^\[octave\]' "$OUT/octave_f_comparison.log"
  grep -q 'maps: 10, A\* failures (nan): 0' "$OUT/octave_f_comparison.log" || fails+=(octave)
fi

log "load at end: $(cut -d' ' -f1-3 /proc/loadavg)"
log "summary:"
log "  planner_1000: goal reached in $solve_ok/$solve_reps repetitions"
grep -h -e '^\[maze\] goal reached' -e '^\[maze\] strict Bresenham' "$OUT/maze_eval.log" 2>/dev/null | sed 's/^/[demo]   /'
if [ ${#fails[@]} -eq 0 ]; then
  log "RESULT: PASS"
  exit 0
else
  log "failed steps: ${fails[*]}"
  log "RESULT: FAIL"
  exit 1
fi
