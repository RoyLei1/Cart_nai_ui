# Cart Navigation UI (draft)

A Flask web UI where an operator picks a destination on the map. The parking-decision
logic then turns that point into a spot where the whole cart fits.
For now the backend is a **simulated cart** (`mock_backend.py`), so the UI can be built and
tested on a laptop without the robot.

## Run
```bash
python3 -m venv venv && ./venv/bin/pip install -r requirements.txt
./venv/bin/python app.py            # open http://127.0.0.1:8080
```
Options:
- `--map path/to/map.yaml` sets the map (default: `maps/workshop_a2m12.yaml`, a slam_toolbox map of the workshop).
- `--speck-area 0.006` clears isolated obstacle specks up to this area in m² (about 8 × 8 cm; 0 keeps them all; see below).
  The area is converted to cells for each map's resolution.
- `--plan-factor N` sets the planning grid to N × the map resolution. By default it is chosen so the cells are about 0.1 m.
- `--view-rotation DEG` fixes the map's on-screen angle by hand. By default the server finds the
  longest straight wall and turns the view so that wall is horizontal at the bottom, with the room
  above it. The same map always opens at the same angle. Only the display rotates: coordinates sent
  to and from the backend stay in the ROS `map` frame. All settings are in metres, so this works at
  any map resolution. A wall may run through doorways and gaps up to 1 m, but at least half of its
  length must be real wall cells.
- `--host 0.0.0.0` lets phones and laptops on the same Wi-Fi open the page (use this on the Jetson).

## What the operator sees
1. **Choose a destination.** Tap the map. To also choose which way the cart faces, drag before releasing.

   **Moving around the map:**

   | Action | Mouse | Touch |
   |---|---|---|
   | Zoom | Scroll wheel or trackpad pinch | Pinch with two fingers |
   | Pan | Drag with the right or middle button | Drag with two fingers |

   While the cart is moving, a normal drag also pans.

   The buttons at the top right are zoom in, zoom out, **show the whole map** and
   **follow the cart**. Follow keeps the cart centred; panning by hand turns it off.

   Keyboard: `+` `-` zoom, `0` whole map, `F` follow, arrow keys pan.

   The grid and the scale bar adjust to the zoom level. When the whole of a big map is on screen,
   a ring marks the cart so it is easy to find.
2. **Confirm.** The backend checks the full cart footprint (1.52 × 0.76 m plus 5 cm padding)
   at that point and answers one of three ways:
   - *Spot is clear* (green): the cart fits at the chosen point.
   - *Spot adjusted* (orange): the nearest spot within 1.5 m that fits and that the cart can reach.
   - *No spot available* (red): nothing within 1.5 m.

   The dashed circle is the area the cart sweeps when it turns in place (radius 0.874 m).
3. **Go.** The cart drives the path, fixes its heading, and holds still for 1 s. It then
   reports **Parked**, or **Parked with offset** when it stopped instead of making many small corrections.
4. **Parking spot occupied.** If a temporary obstacle sits in the spot when the cart gets close,
   the cart stops and waits 8 s. If the spot is still blocked, the state becomes **Blocked**
   and the operator can press **Find another spot**.
5. **STOP** always zeroes velocity. It is a software stop and does not replace the physical E-stop.

The simulation tools at the bottom of the panel drop a box into the parking spot, so you can
test step 4.

## Files
| File | What it does |
|---|---|
| `app.py` | Flask routes: `/api/map`, `/api/config`, `/api/state`, `/api/propose`, `/api/confirm`, `/api/cancel`, `/api/stop` |
| `geometry.py` | Map loading, footprint collision check, planner, **parking-spot selection** (`propose_parking`) |
| `mock_backend.py` | Simulated cart: state machine, driving, settling, blocked-spot handling |
| `templates/index.html`, `static/` | The page (canvas map + side panel), polling `/api/state` about every 150 ms |

## Moving to the real cart
Write a `RosBackend` with the same methods as `MockBackend`:

| Method | ROS side |
|---|---|
| `get_map()` | `/map` (or the Nav2 global costmap) |
| `get_state()` | TF `map → base_link`, `/odom`, feedback from the parking node |
| `propose()` | parking node service: the same `propose_parking()` running on the costmap |
| `confirm()` | parking node action, which uses Nav2 `NavigateToPose` underneath |
| `cancel()` / `stop()` | cancel the action / publish zero `/cmd_vel` |

On the real cart, Nav2 handles the driving. Its tolerances, deadband and settle timing are tuned
on the robot (`StoppedGoalChecker` with `stateful: true`, the velocity smoother's `deadband_velocity`).

## Note about the map
The `workshop_a2m12` map has 835 separate obstacle blobs, and 473 of them are only 1–2 pixels.
Inflated by the cart's size, these specks block most of the floor. Nav2's static layer has the
same problem, so clean the map before navigating (for example with `--speck-area`, or by
editing the `.pgm`).

## Tests
```bash
python -m unittest discover tests -v
```
`tests/test_orientation.py` builds synthetic maps with a known longest wall, so the orientation is
not tuned to one map. The maps are rectangles, triangles, L-shapes, corridors, small rooms and
pentagons at many angles and offsets, at resolutions from 0.025 to 0.1 m. Some add doorways,
furniture, scan specks and laser streaks. Every test checks that the longest side ends up
horizontal (within 2°) at the bottom, with the room above it.
