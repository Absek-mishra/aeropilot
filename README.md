# AeroPilot — Autonomous Drone Navigation & Obstacle Avoidance System

A software-only demonstration of algorithm-based autonomous drone navigation:
graph-search pathfinding (A* and Dijkstra), rule-based re-routing, and
wind/weather-aware flight energy modeling — all checked against known
obstacle coordinates from a city map. There is no camera/LiDAR detection
and no physical flight controller here — this proves the routing and
decision-making logic; embedded hardware deployment is future work.

Part of a two-project portfolio alongside
[AeroSim](https://github.com/Absek-mishra/aerosim), a Formula 1
aerodynamics simulator — both projects share the exact same
headwind/tailwind relative-velocity physics, just adapted from
aerodynamic drag on a race car to flight energy on a drone.

## Project structure

```
AeroPilot/
├── app.py                     # single Flask app — pages, pathfinding API, flight physics
├── stress_test.py             # standalone, re-runnable pathfinding stress test
├── requirements.txt
├── LICENSE                    # MIT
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

Only **one** Python file (`app.py`) exists in the whole project. It serves
all four pages via Flask routes and hosts the two JSON API endpoints
(`/api/map` and `/api/pathfind`) that the Simulation and Algorithm pages
call.

## Run it

```bash
cd AeroPilot
pip install -r requirements.txt
python app.py
```

Then open **http://localhost:5000** in a browser.

- **Dashboard** (`/`) — project overview, tech stack, quick links.
- **Simulation** (`/simulation`) — set start/destination, wind speed/
  direction, weather condition, GPS accuracy, and drone speed, press
  Start, and click the map mid-flight to drop a new obstacle and watch
  it re-route live. Battery remaining, return-home status, and reported
  GPS position all update in real time.
- **Algorithm** (`/algorithm`) — explains the grid representation, runs a
  live A* vs Dijkstra comparison (nodes explored, time taken, path
  length, path efficiency), and shows real, reproducible stress-test
  results (see below).
- **About** (`/about`) — project goal, audience, system architecture,
  Scope &amp; Limitations, roadmap, developer bio, and how this project
  connects to AeroSim.

## How the pathfinding works

1. `app.py` loads `static/data/map.json` and rasterizes the obstacle
   rectangles into a grid (`0` free, `1` obstacle, `2` restricted zone).
2. `/api/pathfind` runs A* and/or Dijkstra over that grid using
   8-directional movement (diagonal cuts through blocked corners are
   disallowed — verified directly, see Performance Evaluation below).
3. Any obstacles you click onto the Simulation map are merged into the
   grid for that request only, so every click triggers a genuine
   recollision-check + re-route against the Flask backend — not a
   client-side approximation.

## How the flight physics works

The drone always targets its set ground speed (arrival time doesn't
change with wind); wind instead changes how hard the motors have to work
to hold that speed, which changes battery cost. For every segment of a
path:

1. A compass heading is calculated for that segment's direction of
   travel.
2. Relative airspeed = ground speed + (wind speed × cos(wind direction −
   heading)) — the same headwind/tailwind vector math used in AeroSim,
   adapted from aerodynamic drag to drone flight energy.
3. Power draw scales with relative airspeed squared, converted to energy
   used for that segment. Rain adds a further +12% to power draw (extra
   rotor resistance); fog is deliberately *not* modeled as a power
   effect, since fog has no meaningful aerodynamic difference from clear
   air at this scale.
4. The same calculation runs in reverse on the return trip, so wind that
   costs energy going out usually helps coming back — and the app
   reports whether the battery actually has enough left to make it home.

**GPS positional uncertainty** is modeled independently of weather (real
GPS is only trivially affected by rain or fog — claiming otherwise would
overstate the effect). The drone's true position, used for all actual
navigation and collision-checking, is never touched; only the
*displayed* "GPS Reported Position" is jittered within your set accuracy
radius, refreshed roughly once per second to mimic how real GPS fixes
arrive periodically rather than continuously.

All physics constants (battery capacity, hover power, drag coefficient,
rain multiplier, meters per grid cell) are documented with their
reasoning directly in `app.py`.

## Performance evaluation

The Algorithm page's stress-test numbers aren't a placeholder — they
come directly from running the real `astar()` / `build_grid()`
functions against randomized scenarios, escalating obstacle density
until failures genuinely started occurring:

| Obstacle Density | Extra Obstacles | Success Rate |
|---|---|---|
| Light  | 3–10   | 100/100 (100%) |
| Medium | 15–30  | 100/100 (100%) |
| Heavy  | 40–70  | 100/100 (100%) |
| Severe | 80–120 | 99/100 (99%)   |

The one failure at Severe density was a genuine, expected limit — random
clutter occasionally sealing off a small pocket entirely, not a bug.

Reproduce this yourself:

```bash
python stress_test.py
```

Fixed random seed (42), so the output matches exactly every time.

## Scope & Limitations

This project is explicit about what it is and isn't — see the full
Scope &amp; Limitations section on the About page for the complete list.
In short: software-only, no physical drone or flight controller,
collision checking against known map data rather than camera/LiDAR
detection, no dynamic/moving obstacles, and simplified (not fully
atmospheric) weather and GPS models.

## License

MIT — see `LICENSE`.

## Version History

**v1.1.1**
- GPS reported position now refreshes about once per second, as described
  above (it was updating every frame)
- Dropping an obstacle while the drone is paused now triggers a re-route on
  Resume (before, the drone flew straight through it)
- Drone movement and the time-remaining readout are now time-based, so
  speed no longer depends on the screen's refresh rate
- The API validates its input and returns a 400 error instead of crashing;
  when no route exists it no longer reports a full battery
- Diagonal step cost uses the exact value of the square root of 2, so A*
  stays strictly optimal
- The server only listens on this computer and debug mode is opt-in
  (`AEROPILOT_DEBUG=1`)
- Repeat clicks on the same cell no longer inflate the obstacle count
- Footer and dashboard version numbers now match this history

**v1.1**
- Wind speed/direction inputs, with real headwind/tailwind physics
- Battery drain and return-home range checking, driven by that same
  wind model
- Weather condition (Clear/Rain) affecting flight power
- GPS positional uncertainty, modeled independently of weather
- Real, reproducible pathfinding stress-test results (`stress_test.py`),
  replacing placeholder example numbers that were previously on the
  Algorithm page
- Finished About page developer bio
- Scope &amp; Limitations section
- Roadmap consolidated from three tiers to two, reflecting everything
  above moving from planned to shipped
- Cross-linked with AeroSim (About page, both directions)
- Added MIT license

**v1.0**
- Initial release: Dashboard, Simulation, Algorithm, About
- A*/Dijkstra pathfinding with live comparison
- Canvas-based city grid with real-time obstacle placement and automatic
  re-routing