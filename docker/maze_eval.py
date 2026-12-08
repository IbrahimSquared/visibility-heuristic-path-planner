#!/usr/bin/env python3
"""Run the visibility-heuristic planner (C++, `solve`, mode=2) on the bundled maze / lab
images and compare against grid baselines computed here on the same free-space mask
(pixel red channel == 255, exactly as environment::loadImage does):

  * A* 8-connected (octile metric; optimal on the 8-connected grid graph)
  * Theta* (any-angle A*, Bresenham line-of-sight; near-optimal Euclidean any-angle path)

The paper (Sec. IV) only reports the 322x322 maze solve time (51 ms, i7-9750H) and states
that the planner is distance sub-optimal vs. any-angle planners; it has no A*/Theta* table
(the bundled MATLAB A* comparison is run separately under Octave).

Usage: maze_eval.py <repo_dir> <out_dir>
All coordinates below are in the C++ config convention for mode=2: (x, y) with the origin
at the bottom-left corner of the image.
"""
import csv
import heapq
import math
import os
import re
import shutil
import subprocess
import sys
import time
from collections import deque

import numpy as np
from PIL import Image

REPO = sys.argv[1] if len(sys.argv) > 1 else "/opt/vhpp"
OUT = sys.argv[2] if len(sys.argv) > 2 else "/out"
EXE = os.path.join(REPO, "visibility_heuristic_planner")
THRESHOLD = float(os.environ.get("MAZE_THRESHOLD", "0.2"))  # paper: 0.2 for mazes

# (image, start rule, end rule). "bottom"/"top": free pixel nearest the centre column in
# the bottom/top rows (paper Fig. 5: start top centre, target bottom centre -- here we use
# the MATLAB d_sample_planner_solving_maze.m points for maze_1 and the same rule for the
# others). "bl"/"tr": free pixel nearest that corner.
CASES = [
    ("maze_1.png", (168, 7), (152, 315)),   # = MATLAB sp_o=[315 169], ep_o=[7 153]
    ("maze_2.png", "bottom", "top"),
    ("maze_3.png", "bottom", "top"),
    ("maze_4.png", "bottom", "top"),
    ("maze_5.png", "bottom", "top"),
    ("maze_6.png", "bl", "tr"),
    ("lab_image_edited.png", "bl", "tr"),
]


def load_free(path):
    img = np.array(Image.open(path).convert("RGB"))
    free_img = img[:, :, 0] == 255           # image rows (top first)
    return free_img[::-1, :].copy()           # free[y_bl, x]


def components(free):
    ny, nx = free.shape
    lab = -np.ones(free.shape, dtype=np.int32)
    sizes = []
    for y0 in range(ny):
        for x0 in range(nx):
            if free[y0, x0] and lab[y0, x0] < 0:
                c = len(sizes)
                q = deque([(x0, y0)])
                lab[y0, x0] = c
                n = 0
                while q:
                    x, y = q.popleft()
                    n += 1
                    for dx in (-1, 0, 1):
                        for dy in (-1, 0, 1):
                            u, v = x + dx, y + dy
                            if 0 <= u < nx and 0 <= v < ny and free[v, u] and lab[v, u] < 0:
                                lab[v, u] = c
                                q.append((u, v))
                sizes.append(n)
    return lab, sizes


def pick(rule, free, lab, comp):
    ny, nx = free.shape
    ys, xs = np.nonzero((lab == comp) & free)
    if rule == "bottom":
        key = ys * 10 * nx + np.abs(xs - nx // 2)
    elif rule == "top":
        key = (ny - 1 - ys) * 10 * nx + np.abs(xs - nx // 2)
    elif rule == "bl":
        key = xs.astype(float) ** 2 + ys.astype(float) ** 2
    elif rule == "tr":
        key = (nx - 1 - xs).astype(float) ** 2 + (ny - 1 - ys).astype(float) ** 2
    i = int(np.argmin(key))
    return int(xs[i]), int(ys[i])


def los(free, a, b):
    """Bresenham line of sight through free cells (same test as tests/solver_regression.cpp)."""
    x, y = a
    dx, dy = abs(b[0] - x), abs(b[1] - y)
    sx = 1 if x < b[0] else -1
    sy = 1 if y < b[1] else -1
    err = dx - dy
    while True:
        if not free[y, x]:
            return False
        if x == b[0] and y == b[1]:
            return True
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x += sx
        if e2 < dx:
            err += dx
            y += sy


def blocked_cells(free, a, b):
    """Number of occupied cells on the Bresenham line a->b."""
    x, y = a
    dx, dy = abs(b[0] - x), abs(b[1] - y)
    sx = 1 if x < b[0] else -1
    sy = 1 if y < b[1] else -1
    err, n = dx - dy, 0
    while True:
        n += not free[y, x]
        if x == b[0] and y == b[1]:
            return n
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x += sx
        if e2 < dx:
            err += dx
            y += sy


NB = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


def astar8(free, s, g):
    ny, nx = free.shape
    def h(p):
        dx, dy = abs(p[0] - g[0]), abs(p[1] - g[1])
        return max(dx, dy) + (math.sqrt(2) - 1) * min(dx, dy)
    gs = {s: 0.0}
    openl = [(h(s), s)]
    closed = set()
    while openl:
        _, p = heapq.heappop(openl)
        if p in closed:
            continue
        if p == g:
            return gs[p], len(closed)
        closed.add(p)
        for dx, dy in NB:
            q = (p[0] + dx, p[1] + dy)
            if not (0 <= q[0] < nx and 0 <= q[1] < ny) or not free[q[1], q[0]]:
                continue
            # no corner cutting through two blocked orthogonal neighbours
            if dx and dy and not (free[p[1], q[0]] or free[q[1], p[0]]):
                continue
            ng = gs[p] + (math.sqrt(2) if dx and dy else 1.0)
            if ng < gs.get(q, math.inf):
                gs[q] = ng
                heapq.heappush(openl, (ng + h(q), q))
    return math.nan, len(closed)


def thetastar(free, s, g):
    ny, nx = free.shape
    d = lambda a, b: math.hypot(a[0] - b[0], a[1] - b[1])
    gs = {s: 0.0}
    par = {s: s}
    openl = [(d(s, g), s)]
    closed = set()
    while openl:
        _, p = heapq.heappop(openl)
        if p in closed:
            continue
        if p == g:
            path = [g]
            while path[-1] != s:
                path.append(par[path[-1]])
            return gs[p], path[::-1]
        closed.add(p)
        pp = par[p]
        for dx, dy in NB:
            q = (p[0] + dx, p[1] + dy)
            if not (0 <= q[0] < nx and 0 <= q[1] < ny) or not free[q[1], q[0]] or q in closed:
                continue
            if dx and dy and not (free[p[1], q[0]] or free[q[1], p[0]]):
                continue
            if los(free, pp, q):
                cand, cp = gs[pp] + d(pp, q), pp
            else:
                cand, cp = gs[p] + d(p, q), p
            if cand < gs.get(q, math.inf):
                gs[q] = cand
                par[q] = cp
                heapq.heappush(openl, (cand + d(q, g), q))
    return math.nan, []


def write_cfg(path, image, start, end):
    with open(path, "w") as f:
        f.write(f"""mode=2
ncols=100
nrows=100
nb_of_obstacles=0
minWidth=10
maxWidth=20
minHeight=10
maxHeight=20
randomSeed=0
seedValue=1
imagePath={image}
start={{{start[0]},{start[1]}}}
end={{{end[0]},{end[1]}}}
max_iter=1000
visibilityThreshold={THRESHOLD}
lightStrength=1
timer=1
saveResults=1
saveCameFrom=1
saveLightSources=1
saveGlobalVisibility=0
saveLocalVisibility=0
saveVisibilityField=0
silent=0
ballRadius=5
""")


def planner_path(repo, free, end):
    ls = np.loadtxt(os.path.join(repo, "output/lightSources.txt"), dtype=int, ndmin=2)
    cf = np.loadtxt(os.path.join(repo, "output/cameFrom.txt"))  # cf[y_bl, x]
    path = [tuple(end)]
    x, y = end
    t, t_old = cf[y, x], None
    while t != t_old and len(path) < 10000:
        t_old = t
        x, y = ls[int(t)]
        path.append((int(x), int(y)))
        t = cf[y, x]
    return path[::-1]


def main():
    os.makedirs(OUT, exist_ok=True)
    rows = []
    for image, srule, erule in CASES:
        ipath = os.path.join(REPO, "images", image)
        free = load_free(ipath)
        ny, nx = free.shape
        lab, sizes = components(free)
        if isinstance(srule, tuple):
            s = srule
            comp = lab[s[1], s[0]]
        else:
            comp = int(np.argmax(sizes))
            s = pick(srule, free, lab, comp)
        g = erule if isinstance(erule, tuple) else pick(erule, free, lab, comp)
        assert free[s[1], s[0]] and free[g[1], g[0]] and lab[g[1], g[0]] == comp, (image, s, g)

        cfg = os.path.join(OUT, f"maze_{os.path.splitext(image)[0]}.config")
        write_cfg(cfg, ipath, s, g)
        times, out = [], ""
        for rep in range(int(os.environ.get("MAZE_REPS", "5"))):
            r = subprocess.run([EXE, "solve", cfg], cwd=REPO, capture_output=True, text=True)
            out = r.stdout
            m = re.search(r"Execution time in us: (\d+)", out)
            if not m:
                break
            times.append(int(m.group(1)))
        with open(os.path.join(OUT, f"solve_{os.path.splitext(image)[0]}.log"), "w") as f:
            f.write(out)
        m = re.search(r"Path length: ([0-9.eE+-]+)", out)
        if not times or not m:
            print(f"[maze] {image}: planner FAILED\n{out[-600:]}")
            rows.append(dict(map=image, size=f"{nx}x{ny}", start=s, end=g, vis_len="nan",
                             vis_ms="nan", waypoints=0, ends_ok=False, collision_free=False,
                             astar8_len="nan", theta_len="nan", gap_theta_pct="nan"))
            continue
        vlen = float(m.group(1))
        path = planner_path(REPO, free, g)
        ok_ends = path[0] == tuple(s) and path[-1] == tuple(g)
        nblk = [blocked_cells(free, a, b) for a, b in zip(path, path[1:])]
        cfree = ok_ends and sum(nblk) == 0
        segs_blk, cells_blk = sum(1 for n in nblk if n), sum(nblk)
        rlen = sum(math.hypot(a[0] - b[0], a[1] - b[1]) for a, b in zip(path, path[1:]))
        try:
            shutil.copyfile(os.path.join(REPO, "output/ResultingPath.png"),
                       os.path.join(OUT, f"path_{os.path.splitext(image)[0]}.png"))
        except OSError:
            pass
        t0 = time.time(); a8, _ = astar8(free, tuple(s), tuple(g)); ta = time.time() - t0
        t0 = time.time(); th, _ = thetastar(free, tuple(s), tuple(g)); tt = time.time() - t0
        row = dict(map=image, size=f"{nx}x{ny}", start=s, end=g, vis_len=f"{vlen:.1f}",
                   vis_ms=f"{np.median(times)/1000:.2f}", waypoints=len(path) - 2,
                   ends_ok=ok_ends, collision_free=cfree, segs_blocked=segs_blk,
                   cells_blocked=cells_blk, astar8_len=f"{a8:.1f}", theta_len=f"{th:.1f}",
                   gap_theta_pct=f"{100*(vlen-th)/th:+.1f}",
                   py_astar8_s=f"{ta:.2f}", py_theta_s=f"{tt:.2f}")
        rows.append(row)
        print(f"[maze] {image} {nx}x{ny} start={s} end={g}: visibility planner len={vlen:.1f} "
              f"(recomputed {rlen:.1f}), median solve {np.median(times)/1000:.2f} ms over "
              f"{len(times)} runs, {len(path)-2} intermediate waypoints, endpoints ok={ok_ends}, "
              f"Bresenham-collision-free={cfree} ({segs_blk}/{len(path)-1} segments touch "
              f"{cells_blk} occupied cells); "
              f"A*8 len={a8:.1f}; Theta* len={th:.1f}; gap vs Theta*={100*(vlen-th)/th:+.1f}%",
              flush=True)
    keys = ["map", "size", "start", "end", "vis_len", "vis_ms", "waypoints", "ends_ok",
            "collision_free", "segs_blocked", "cells_blocked",
            "astar8_len", "theta_len", "gap_theta_pct", "py_astar8_s", "py_theta_s"]
    with open(os.path.join(OUT, "maze_results.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys, restval="")
        w.writeheader()
        w.writerows(rows)
    bad = [r["map"] for r in rows if not r.get("ends_ok")]
    print(f"[maze] {len(rows) - len(bad)}/{len(rows)} maps solved (path start->goal found); "
          f"strictly collision-free (Bresenham): {sum(bool(r['collision_free']) for r in rows)}"
          f"/{len(rows)}" + (f"; failed: {bad}" if bad else ""))
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
