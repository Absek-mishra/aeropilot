"""
Autonomous Drone Navigation & Obstacle Avoidance System
--------------------------------------------------------
Single Flask application serving every page of the project
(Dashboard, Simulation, Algorithm, About) and hosting the
pathfinding engine (A*, Dijkstra) used by the Simulation and
Algorithm pages.

This is a software-only demonstration of algorithm-based
autonomous decision making (graph search + rule-based
replanning). Obstacles are known coordinates read from the
city map data -- this is coordinate-based collision checking,
not sensor/computer-vision based detection.
"""

import heapq
import json
import os
import time

from flask import Flask, jsonify, render_template, request

app = Flask(__name__)

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
MAP_PATH = os.path.join(BASE_DIR, "static", "data", "map.json")

FREE = 0
OBSTACLE = 1
RESTRICTED = 2


# ----------------------------------------------------------------------
# Map / grid helpers
# ----------------------------------------------------------------------

def load_map():
    with open(MAP_PATH, "r") as f:
        return json.load(f)


def build_grid(map_data, extra_obstacles=None):
    """Builds a 2D occupancy grid from the static map obstacles plus any
    obstacles the user placed during the live simulation.

    0 = free space, 1 = obstacle (building/tree/pole), 2 = restricted zone
    """
    cols = map_data["grid_cols"]
    rows = map_data["grid_rows"]
    grid = [[FREE for _ in range(cols)] for _ in range(rows)]

    for obs in map_data.get("obstacles", []):
        value = RESTRICTED if obs["type"] == "restricted" else OBSTACLE
        for gy in range(obs["y"], obs["y"] + obs["h"]):
            for gx in range(obs["x"], obs["x"] + obs["w"]):
                if 0 <= gy < rows and 0 <= gx < cols:
                    grid[gy][gx] = value

    for pt in (extra_obstacles or []):
        gx, gy = int(pt[0]), int(pt[1])
        if 0 <= gy < rows and 0 <= gx < cols:
            grid[gy][gx] = OBSTACLE

    return grid


def in_bounds(grid, x, y):
    return 0 <= y < len(grid) and 0 <= x < len(grid[0])


def is_walkable(grid, x, y):
    return in_bounds(grid, x, y) and grid[y][x] == FREE


def neighbors(grid, node):
    x, y = node
    # 8-directional movement (cardinal + diagonal)
    candidates = [
        (x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1),
        (x + 1, y + 1), (x - 1, y - 1), (x + 1, y - 1), (x - 1, y + 1),
    ]
    result = []
    for nx, ny in candidates:
        if is_walkable(grid, nx, ny):
            # prevent cutting diagonally through a blocked corner
            if nx != x and ny != y:
                if not is_walkable(grid, nx, y) or not is_walkable(grid, x, ny):
                    continue
            cost = 1.4142 if nx != x and ny != y else 1.0
            result.append(((nx, ny), cost))
    return result


def reconstruct_path(came_from, current):
    path = [current]
    while current in came_from:
        current = came_from[current]
        path.append(current)
    path.reverse()
    return path


def heuristic(a, b):
    # Euclidean distance heuristic (matches 8-directional movement)
    return ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5


def astar(grid, start, goal):
    start, goal = tuple(start), tuple(goal)
    t0 = time.perf_counter()
    open_heap = [(0, start)]
    came_from = {}
    g_score = {start: 0}
    explored = 0
    visited = set()

    while open_heap:
        _, current = heapq.heappop(open_heap)
        if current in visited:
            continue
        visited.add(current)
        explored += 1

        if current == goal:
            path = reconstruct_path(came_from, current)
            return {
                "path": path,
                "found": True,
                "nodes_explored": explored,
                "time_ms": round((time.perf_counter() - t0) * 1000, 3),
                "path_length": round(path_length(path), 2),
            }

        for neighbor, cost in neighbors(grid, current):
            tentative_g = g_score[current] + cost
            if tentative_g < g_score.get(neighbor, float("inf")):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                f_score = tentative_g + heuristic(neighbor, goal)
                heapq.heappush(open_heap, (f_score, neighbor))

    return {
        "path": [],
        "found": False,
        "nodes_explored": explored,
        "time_ms": round((time.perf_counter() - t0) * 1000, 3),
        "path_length": 0,
    }


def dijkstra(grid, start, goal):
    start, goal = tuple(start), tuple(goal)
    t0 = time.perf_counter()
    open_heap = [(0, start)]
    came_from = {}
    g_score = {start: 0}
    explored = 0
    visited = set()

    while open_heap:
        dist, current = heapq.heappop(open_heap)
        if current in visited:
            continue
        visited.add(current)
        explored += 1

        if current == goal:
            path = reconstruct_path(came_from, current)
            return {
                "path": path,
                "found": True,
                "nodes_explored": explored,
                "time_ms": round((time.perf_counter() - t0) * 1000, 3),
                "path_length": round(path_length(path), 2),
            }

        for neighbor, cost in neighbors(grid, current):
            tentative = g_score[current] + cost
            if tentative < g_score.get(neighbor, float("inf")):
                came_from[neighbor] = current
                g_score[neighbor] = tentative
                heapq.heappush(open_heap, (tentative, neighbor))

    return {
        "path": [],
        "found": False,
        "nodes_explored": explored,
        "time_ms": round((time.perf_counter() - t0) * 1000, 3),
        "path_length": 0,
    }


def path_length(path):
    total = 0.0
    for i in range(1, len(path)):
        (x1, y1), (x2, y2) = path[i - 1], path[i]
        total += ((x2 - x1) ** 2 + (y2 - y1) ** 2) ** 0.5
    return total


def nearest_free_cell(grid, point):
    """If a requested start/destination lands on a blocked cell, snap it to
    the closest free cell so the demo never silently fails."""
    x, y = int(point[0]), int(point[1])
    if is_walkable(grid, x, y):
        return (x, y)
    rows, cols = len(grid), len(grid[0])
    for radius in range(1, max(rows, cols)):
        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                nx, ny = x + dx, y + dy
                if is_walkable(grid, nx, ny):
                    return (nx, ny)
    return (x, y)


def build_log(result, algorithm_label):
    steps = ["Mission Started", "Reading Map Data"]
    if result["nodes_explored"] and result.get("path"):
        steps.append(f"Obstacle Registered in Path")
    steps.append(f"Calculating Route ({algorithm_label})")
    if result["found"]:
        steps.append("Safe Route Found")
        steps.append("Mission Continued")
        steps.append("Destination Reached")
    else:
        steps.append("No Safe Route Available")
    return steps


# ----------------------------------------------------------------------
# Page routes
# ----------------------------------------------------------------------

@app.route("/")
def dashboard():
    return render_template("dashboard.html", active_page="dashboard")


@app.route("/simulation")
def simulation():
    return render_template("simulation.html", active_page="simulation")


@app.route("/algorithm")
def algorithm():
    return render_template("algorithm.html", active_page="algorithm")


@app.route("/about")
def about():
    return render_template("about.html", active_page="about")


# ----------------------------------------------------------------------
# API routes
# ----------------------------------------------------------------------

@app.route("/api/map")
def api_map():
    """Returns the static city map data used to render the Canvas grid."""
    return jsonify(load_map())


@app.route("/api/pathfind", methods=["POST"])
def api_pathfind():
    """
    Body JSON:
    {
      "start": [x, y],
      "destination": [x, y],
      "extra_obstacles": [[x, y], ...]   // user-placed obstacles this run
      "algorithm": "astar" | "dijkstra" | "compare"
    }
    """
    data = request.get_json(force=True) or {}
    map_data = load_map()

    start = data.get("start", map_data["default_start"])
    destination = data.get("destination", map_data["default_destination"])
    extra_obstacles = data.get("extra_obstacles", [])
    algorithm_choice = data.get("algorithm", "astar")

    grid = build_grid(map_data, extra_obstacles)
    start = nearest_free_cell(grid, start)
    destination = nearest_free_cell(grid, destination)

    response = {"start": start, "destination": destination}

    if algorithm_choice == "compare":
        a_result = astar(grid, start, destination)
        d_result = dijkstra(grid, start, destination)
        response["astar"] = a_result
        response["dijkstra"] = d_result
        response["path"] = a_result["path"]
        response["log"] = build_log(a_result, "A* vs Dijkstra")
        efficiency = None
        if a_result["found"] and a_result["path_length"] > 0:
            efficiency = round(d_result["path_length"] / a_result["path_length"], 3) \
                if a_result["path_length"] else None
        response["path_efficiency"] = efficiency
    else:
        fn = dijkstra if algorithm_choice == "dijkstra" else astar
        label = "Dijkstra" if algorithm_choice == "dijkstra" else "A*"
        result = fn(grid, start, destination)
        response["result"] = result
        response["path"] = result["path"]
        response["log"] = build_log(result, label)

    return jsonify(response)


if __name__ == "__main__":
    app.run(debug=True, host="0.0.0.0", port=5000)
