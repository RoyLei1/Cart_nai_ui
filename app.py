"""Cart navigation UI (draft). Run: python app.py  ->  open http://127.0.0.1:8080

On the Jetson use --host 0.0.0.0 so phones/laptops on the same Wi-Fi can open it.
"""
import argparse
import os
from functools import wraps

from flask import Flask, jsonify, render_template, request

import geometry as geo
from mock_backend import BusyError, MockBackend

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_MAP = os.path.join(HERE, "maps", "workshop_a2m12.yaml")

app = Flask(__name__)
backend = None


def _body():
    return request.get_json(silent=True) or {}


@app.get("/")
def index():
    return render_template("index.html", read_only=app.config.get("READ_ONLY", False))


@app.get("/api/map")
def api_map():
    return jsonify(backend.get_map())


@app.get("/api/config")
def api_config():
    return jsonify(backend.get_config())


@app.get("/api/state")
def api_state():
    if app.config.get("READ_ONLY", False) and request.args.get("compact") == "1":
        return jsonify(backend.get_state(compact=True))
    return jsonify(backend.get_state())


def simulator_only(handler):
    @wraps(handler)
    def guarded(*args, **kwargs):
        if app.config.get("READ_ONLY", False):
            return jsonify(error="Live telemetry is read-only."), 405
        return handler(*args, **kwargs)
    return guarded


@app.post("/api/propose")
@simulator_only
def api_propose():
    b = _body()
    try:
        x, y = float(b["x"]), float(b["y"])
        yaw = None if b.get("yaw") is None else float(b["yaw"])
    except (KeyError, TypeError, ValueError):
        return jsonify(error="x and y are required numbers."), 400
    try:
        return jsonify(backend.propose(x, y, yaw))
    except BusyError as e:
        return jsonify(error=str(e)), 409


@app.post("/api/confirm")
@simulator_only
def api_confirm():
    try:
        backend.confirm(int(_body().get("id", -1)))
        return jsonify(ok=True)
    except BusyError as e:
        return jsonify(error=str(e)), 409


@app.post("/api/cancel")
@simulator_only
def api_cancel():
    backend.cancel()
    return jsonify(ok=True)


@app.post("/api/stop")
@simulator_only
def api_stop():
    backend.stop()
    return jsonify(ok=True)


@app.post("/api/sim/box")
@simulator_only
def api_sim_box():
    try:
        backend.sim_box_at_spot()
        return jsonify(ok=True)
    except BusyError as e:
        return jsonify(error=str(e)), 409


@app.post("/api/sim/clear")
@simulator_only
def api_sim_clear():
    backend.sim_clear_boxes()
    return jsonify(ok=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default=DEFAULT_MAP, help="map .yaml from map_saver / slam_toolbox")
    ap.add_argument("--speck-cells", type=int, default=6,
                    help="clear isolated obstacle blobs up to this many map cells (0 = keep all)")
    ap.add_argument("--plan-factor", type=int, default=3, help="planning grid = map resolution x this")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=int(os.environ.get("PORT", 8080)))
    ap.add_argument("--mode", choices=("sim", "live"), default="sim")
    ap.add_argument("--map-topic", default="/map")
    ap.add_argument("--map-volatile", action="store_true", help="for a volatile map publisher")
    ap.add_argument("--map-frame", default="map")
    ap.add_argument("--base-frame", default="base_link")
    ap.add_argument("--odom-topic", default="/odom")
    ap.add_argument("--path-topic", default="/plan", help="nav_msgs/Path in the map frame ('' to skip)")
    ap.add_argument("--scan-topics", default="/scan",
                    help="comma-separated sensor_msgs/LaserScan topics drawn as live points ('' to skip)")
    ap.add_argument("--goal-topic", default="/goal_pose", help="geometry_msgs/PoseStamped goal ('' to skip)")
    ap.add_argument("--nav-status-topic", default="/navigate_to_pose/_action/status",
                    help="existing NavigateToPose status topic ('' to skip)")
    battery = ap.add_mutually_exclusive_group()
    battery.add_argument("--battery-topic", help="existing sensor_msgs/BatteryState")
    battery.add_argument("--battery-file", help="latest normalized battery sample JSON")
    args = ap.parse_args()

    global backend
    app.config["READ_ONLY"] = args.mode == "live"
    if app.config["READ_ONLY"]:
        from live_backend import LiveBackend

        backend = LiveBackend(args)
    else:
        grid = geo.load_map_yaml(args.map)
        if args.speck_cells > 0:
            grid, n = geo.remove_specks(grid, args.speck_cells)
            print(f"Cleared {n} isolated obstacle specks (<= {args.speck_cells} cells).")
        backend = MockBackend(grid, geo.downsample(grid, args.plan_factor))
    try:
        app.run(host=args.host, port=args.port, threaded=True, debug=False)
    finally:
        if app.config["READ_ONLY"]:
            backend.close()


if __name__ == "__main__":
    main()
