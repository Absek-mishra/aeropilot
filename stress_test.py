"""
AeroPilot -- Pathfinding Stress Test

Runs the real astar()/dijkstra()/build_grid() functions from app.py
against randomly generated scenarios, escalating obstacle density until
failures genuinely start occurring. This is what actually produced the
numbers shown on the Algorithm page's "Performance Evaluation" section
-- run this file yourself to reproduce them exactly (fixed seed=42).

Usage:
    python stress_test.py
"""

import random
from app import load_map, build_grid, astar, dijkstra, nearest_free_cell, is_walkable

SEED = 42
N_TRIALS = 100


def random_free_cell(grid, rng, cols, rows, exclude=()):
    for _ in range(200):
        x, y = rng.randrange(cols), rng.randrange(rows)
        if is_walkable(grid, x, y) and (x, y) not in exclude:
            return (x, y)
    return None


def run_stress_test(base_grid, cols, rows, map_data, n_trials, obstacle_range, seed):
    rng = random.Random(seed)
    successes = 0
    failures = []

    for trial in range(n_trials):
        start = random_free_cell(base_grid, rng, cols, rows)
        dest = random_free_cell(base_grid, rng, cols, rows, exclude={start})

        n_extra = rng.randint(*obstacle_range)
        extra_obstacles = []
        for _ in range(n_extra):
            pt = random_free_cell(base_grid, rng, cols, rows, exclude={start, dest})
            if pt:
                extra_obstacles.append(list(pt))

        grid = build_grid(map_data, extra_obstacles)
        s = nearest_free_cell(grid, start)
        d = nearest_free_cell(grid, dest)

        result = astar(grid, s, d)
        if result["found"]:
            successes += 1
        else:
            failures.append({"trial": trial, "start": start, "dest": dest, "n_obstacles": n_extra})

    return successes, failures


def main():
    map_data = load_map()
    base_grid = build_grid(map_data)
    rows, cols = len(base_grid), len(base_grid[0])

    print(f"Loaded map: {cols}x{rows} grid, {len(map_data['obstacles'])} static obstacles\n")

    # ---- Algorithm Performance Table (single representative run) ----
    grid = build_grid(map_data)
    start = nearest_free_cell(grid, tuple(map_data["default_start"]))
    dest = nearest_free_cell(grid, tuple(map_data["default_destination"]))

    a_result = astar(grid, start, dest)
    d_result = dijkstra(grid, start, dest)

    print("=== Algorithm Performance Table (default start/destination) ===")
    print(f"  A*:       nodes_explored={a_result['nodes_explored']}, "
          f"time_ms={a_result['time_ms']}, path_length={a_result['path_length']}")
    print(f"  Dijkstra: nodes_explored={d_result['nodes_explored']}, "
          f"time_ms={d_result['time_ms']}, path_length={d_result['path_length']}")
    if a_result["path_length"]:
        efficiency = round(d_result["path_length"] / a_result["path_length"], 3)
        print(f"  Path efficiency: {efficiency}")
    print()

    # ---- Escalating stress test ----
    print("=== Success Rate: escalating obstacle density until failures occur ===")
    tiers = [
        ("Light", (3, 10)),
        ("Medium", (15, 30)),
        ("Heavy", (40, 70)),
        ("Severe", (80, 120)),
    ]
    for label, obstacle_range in tiers:
        successes, failures = run_stress_test(
            base_grid, cols, rows, map_data, N_TRIALS, obstacle_range, SEED
        )
        print(f"  {label:8s} ({obstacle_range[0]}-{obstacle_range[1]} extra obstacles): "
              f"{successes}/{N_TRIALS} succeeded ({successes}%)")
        if failures:
            f = failures[0]
            print(f"    First failure -- trial #{f['trial']}, start={f['start']}, "
                  f"dest={f['dest']}, {f['n_obstacles']} obstacles placed")


if __name__ == "__main__":
    main()