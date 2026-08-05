# AeroPilot — Autonomous Drone Navigation & Obstacle Avoidance System

A software-only demonstration of algorithm-based autonomous drone navigation:
graph-search pathfinding (A* and Dijkstra) plus rule-based re-routing, checked
against known obstacle coordinates from a city map. There is no camera/LiDAR
detection and no physical flight controller here — this proves the routing
logic; embedded hardware deployment is future work.

## Project structure

```
AeroPilot/
├── app.py                     # single Flask app — serves every page + the pathfinding API
├── requirements.txt
├── templates/
│   ├── base.html              # shared nav bar + footer
│   ├── dashboard.html         # Dashboard page  → route "/"
│   ├── simulation.html        # Simulation page → route "/simulation"
│   ├── algorithm.html         # Algorithm page  → route "/algorithm"
│   └── about.html             # About page      → route "/about"
└── static/
    ├── css/style.css          # shared HUD/cockpit theme for all pages
    ├── js/simulation.js       # Canvas rendering + controls for the Simulation page
    ├── js/algorithm.js        # example grid + live A*/Dijkstra comparison
    └── data/map.json          # static city map: obstacles, restricted zones, defaults
```

Only **one** Python file (`app.py`) exists in the whole project. It serves all
four pages via Flask routes and hosts the two JSON API endpoints
(`/api/map` and `/api/pathfind`) that the Simulation and Algorithm pages call.

## Run it

```bash
cd AeroPilot
pip install -r requirements.txt
python app.py
```

Then open **http://localhost:5000** in a browser.

- **Dashboard** (`/`) — project overview, tech stack, quick links.
- **Simulation** (`/simulation`) — set start/destination, press Start, and
  click the map mid-flight to drop a new obstacle and watch it re-route live.
- **Algorithm** (`/algorithm`) — explains the grid representation and runs a
  live A* vs Dijkstra comparison (nodes explored, time taken, path length,
  path efficiency) against the same map.
- **About** (`/about`) — project goal, audience, system architecture, roadmap,
  and developer bio (fill in the bracketed placeholders with your own story).

## How the pathfinding works

1. `app.py` loads `static/data/map.json` and rasterizes the obstacle
   rectangles into a grid (`0` free, `1` obstacle, `2` restricted zone).
2. `/api/pathfind` runs A* and/or Dijkstra over that grid using 8-directional
   movement (diagonal cuts through blocked corners are disallowed).
3. Any obstacles you click onto the Simulation map are merged into the grid
   for that request only, so every click triggers a genuine recollision-check
   + re-route against the Flask backend — not a client-side approximation.