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
import math
import os
import time

from flask import Flask, jsonify, render_template, request

app = Flask(__name__)

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
MAP_PATH = os.path.join(BASE_DIR, "static", "data", "map.json")

FREE = 0
OBSTACLE = 1
RESTRICTED = 2

# Exact diagonal step cost. The old rounded value (1.4142) was slightly
# smaller than the true diagonal, which made the Euclidean heuristic
# very slightly inadmissible.
DIAGONAL_COST = math.sqrt(2)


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
            cost = DIAGONAL_COST if nx != x and ny != y else 1.0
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


# ----------------------------------------------------------------------
# Flight physics (wind + battery)
#
# The existing Drone Speed slider (1-10) already drives the visual
# animation ("cells per second") and stays completely untouched here.
# GROUND_SPEED_MS_PER_UNIT gives that SAME slider value a separate,
# real-world meaning for physics: slider=1 -> 3 m/s (10.8 km/h),
# slider=10 -> 30 m/s (108 km/h) -- a realistic range for a small
# delivery-class drone.
#
# The drone always targets its set GROUND speed (arrival time is not
# affected by wind); wind instead changes how hard the motors have to
# work to hold that ground speed, which changes ENERGY cost. This
# mirrors AeroSim's headwind/tailwind vector math exactly, just
# relabeled from aerodynamic drag to flight energy.
# ----------------------------------------------------------------------

CELL_METERS = 25
# Each grid cell = ~25 real-world meters. The 44x26 grid becomes a
# ~1.1km x 0.65km area -- a plausible small urban district.

GROUND_SPEED_MS_PER_UNIT = 3.0

BATTERY_CAPACITY_WH = 90.0
# Typical small-quadcopter battery capacity (Mavic-class).

HOVER_POWER_W = 180.0
# Baseline power draw just to stay airborne at zero relative airspeed.

DRAG_POWER_COEFFICIENT = 0.8
# Extra power scales with relative airspeed squared (same "drag scales
# with v^2" principle as AeroSim). At a 15 m/s cruise this roughly
# doubles total power draw versus pure hover -- a realistic ballpark.

RAIN_POWER_MULTIPLIER = 1.12
# Rain adds power draw from water resistance on the rotors and reduced
# motor/battery efficiency when wet -- a real, documented effect,
# generally reported in the 10-15% range for small multirotors.
#
# Fog is deliberately NOT modeled as a power or GPS effect here: fog has
# no meaningful aerodynamic difference from clear air at these scales,
# and real GPS (a satellite radio signal) is only trivially affected by
# fog or rain in practice -- claiming a bigger effect than that would be
# exactly the kind of overclaiming this project has tried to avoid
# throughout. GPS uncertainty below is modeled as its own independent
# setting instead, representing receiver/satellite-geometry variability.


def heading_degrees(from_point, to_point):
    """Compass bearing of travel for one path segment: 0=North, 90=East,
    180=South, 270=West. Canvas y increases downward, so -y = North."""
    dx = to_point[0] - from_point[0]
    dy = to_point[1] - from_point[1]
    if dx == 0 and dy == 0:
        return 0.0
    return math.degrees(math.atan2(dx, -dy)) % 360


def relative_airspeed_ms(ground_speed_ms, wind_speed_ms, wind_direction_deg, heading_deg):
    """wind_direction is where the wind blows FROM. When wind_direction
    equals heading (wind source = direction of travel), that's a
    headwind -> increases relative airspeed. Deliberately NOT floored
    at zero: a tailwind stronger than ground speed means the drone must
    actively brake against it, which also costs energy -- squaring this
    value in the power formula handles that correctly either way."""
    angle_diff = math.radians(wind_direction_deg - heading_deg)
    return ground_speed_ms + wind_speed_ms * math.cos(angle_diff)


def compute_flight_physics(path, ground_speed_ms, wind_speed_ms, wind_direction_deg, weather="clear"):
    total_distance_m = 0.0
    total_energy_wh = 0.0
    total_time_s = 0.0

    for i in range(1, len(path)):
        a, b = path[i - 1], path[i]
        seg_m = ((b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2) ** 0.5 * CELL_METERS
        heading = heading_degrees(a, b)
        v_rel = relative_airspeed_ms(ground_speed_ms, wind_speed_ms, wind_direction_deg, heading)
        power_w = HOVER_POWER_W + DRAG_POWER_COEFFICIENT * (v_rel ** 2)
        if weather == "rain":
            power_w *= RAIN_POWER_MULTIPLIER
        seg_time_s = seg_m / ground_speed_ms if ground_speed_ms > 0 else 0

        total_distance_m += seg_m
        total_time_s += seg_time_s
        total_energy_wh += power_w * (seg_time_s / 3600)

    return {
        "distance_m": round(total_distance_m, 1),
        "energy_wh": round(total_energy_wh, 2),
        "time_s": round(total_time_s, 1),
    }


def battery_report(outbound_path, ground_speed_ms, wind_speed_ms, wind_direction_deg, weather="clear"):
    outbound = compute_flight_physics(outbound_path, ground_speed_ms, wind_speed_ms, wind_direction_deg, weather)
    ret = compute_flight_physics(list(reversed(outbound_path)), ground_speed_ms, wind_speed_ms, wind_direction_deg, weather)

    remaining_after_dest = BATTERY_CAPACITY_WH - outbound["energy_wh"]
    remaining_after_return = remaining_after_dest - ret["energy_wh"]

    return {
        "outbound": outbound,
        "return": ret,
        "battery_capacity_wh": BATTERY_CAPACITY_WH,
        "battery_remaining_after_destination_pct": round(remaining_after_dest / BATTERY_CAPACITY_WH * 100, 1),
        "battery_remaining_after_return_pct": round(remaining_after_return / BATTERY_CAPACITY_WH * 100, 1),
        "can_return_home": remaining_after_dest >= ret["energy_wh"],
    }


def battery_profile(flown_path, path, ground_speed_ms, wind_speed_ms, wind_direction_deg, weather="clear"):
    """Battery % at each cell of the current route, counting the cells
    already flown before a re-route. The page uses this to show the
    battery level during the flight, not only at the end."""
    profile = []
    for i in range(1, len(path) + 1):
        used = compute_flight_physics(flown_path + path[:i], ground_speed_ms, wind_speed_ms, wind_direction_deg, weather)
        profile.append((BATTERY_CAPACITY_WH - used["energy_wh"]) / BATTERY_CAPACITY_WH * 100)
    return profile


def build_log(result, algorithm_label, has_extra_obstacles=False):
    steps = ["Mission Started", "Reading Map Data"]
    if has_extra_obstacles:
        steps.append("Obstacle Registered in Path")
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
    data = request.get_json(force=True, silent=True)
    if not isinstance(data, dict):
        return jsonify({"error": "Request body must be a JSON object."}), 400
    map_data = load_map()

    start = data.get("start", map_data["default_start"])
    destination = data.get("destination", map_data["default_destination"])
    extra_obstacles = data.get("extra_obstacles", [])
    algorithm_choice = data.get("algorithm", "astar")

    weather = data.get("weather", "clear")

    # Validate everything the client sends, so bad input gives a clear
    # 400 instead of a 500 crash.
    try:
        speed_units = float(data.get("speed", map_data["default_speed"]))
        wind_speed_ms = float(data.get("wind_speed", 0))
        wind_direction_deg = float(data.get("wind_direction", 0))
        start = [int(start[0]), int(start[1])]
        destination = [int(destination[0]), int(destination[1])]
        extra_obstacles = [[int(p[0]), int(p[1])] for p in extra_obstacles]
        flown_path = [(int(p[0]), int(p[1])) for p in data.get("flown_path", [])]
    except (TypeError, ValueError, IndexError):
        return jsonify({"error": "Invalid numeric input."}), 400
    if not 0 <= speed_units <= 100 or not 0 <= wind_speed_ms <= 100:
        return jsonify({"error": "Speed or wind speed out of range."}), 400
    if weather not in ("clear", "rain"):
        weather = "clear"
    if algorithm_choice not in ("astar", "dijkstra", "compare"):
        algorithm_choice = "astar"
    ground_speed_ms = speed_units * GROUND_SPEED_MS_PER_UNIT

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
        response["log"] = build_log(a_result, "A* vs Dijkstra", bool(extra_obstacles))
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
        response["log"] = build_log(result, label, bool(extra_obstacles))

    # No route means no flight, so there is no battery figure to report
    # (before this, an empty path reported 100% battery and "can return").
    if response["path"]:
        response["flight_physics"] = battery_report(
            flown_path + response["path"], ground_speed_ms, wind_speed_ms, wind_direction_deg, weather
        )
        response["battery_profile_pct"] = battery_profile(
            flown_path, response["path"], ground_speed_ms, wind_speed_ms, wind_direction_deg, weather
        )
    else:
        response["flight_physics"] = None

    return jsonify(response)


if __name__ == "__main__":
    # Debug mode and network exposure together would let anyone on the
    # same Wi-Fi run code through Flask's debugger, so debug is opt-in and
    # the server only listens on this computer by default.
    #   Windows PowerShell:  $env:AEROPILOT_DEBUG="1"; python app.py
    app.run(
        debug=os.environ.get("AEROPILOT_DEBUG") == "1",
        host="127.0.0.1",
        port=5000,
    )
