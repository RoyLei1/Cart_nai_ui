"""Cart navigation UI (draft). Run: python app.py  ->  open http://127.0.0.1:8080

On the Jetson use --host 0.0.0.0 so phones/laptops on the same Wi-Fi can open it.
"""
import argparse
import math
import os
import uuid

from flask import Flask, jsonify, render_template, request

import geometry as geo
from mock_backend import BusyError, MockBackend

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_MAP = os.path.join(HERE, "maps", "workshop_a2m12.yaml")

app = Flask(__name__)
backend = None
view_rot = 0.0      # radians; the page draws the map rotated by this angle
MAP_ID = uuid.uuid4().hex[:12]   # new on every server start; an open page reloads when it changes


def _body():
    return request.get_json(silent=True) or {}


@app.get("/")
def index():
    return render_template("index.html")


@app.get("/api/map")
def api_map():
    msg = backend.get_map()
    msg["view_rotation"] = view_rot
    msg["map_id"] = MAP_ID
    return jsonify(msg)


@app.get("/api/config")
def api_config():
    return jsonify(backend.get_config())


@app.get("/api/state")
def api_state():
    st = backend.get_state()
    st["map_id"] = MAP_ID
    return jsonify(st)


@app.post("/api/propose")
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
def api_confirm():
    try:
        backend.confirm(int(_body().get("id", -1)))
        return jsonify(ok=True)
    except BusyError as e:
        return jsonify(error=str(e)), 409


@app.post("/api/cancel")
def api_cancel():
    backend.cancel()
    return jsonify(ok=True)


@app.post("/api/stop")
def api_stop():
    backend.stop()
    return jsonify(ok=True)


@app.post("/api/sim/box")
def api_sim_box():
    try:
        backend.sim_box_at_spot()
        return jsonify(ok=True)
    except BusyError as e:
        return jsonify(error=str(e)), 409


@app.post("/api/sim/clear")
def api_sim_clear():
    backend.sim_clear_boxes()
    return jsonify(ok=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default=DEFAULT_MAP, help="map .yaml from map_saver / slam_toolbox")
    ap.add_argument("--speck-area", type=float, default=geo.SPECK_AREA,
                    help="clear isolated obstacle blobs up to this area in m^2 (0 = keep all)")
    ap.add_argument("--view-rotation", type=float, default=None,
                    help="rotate the map view by this many degrees (default: auto, longest wall at the bottom)")
    ap.add_argument("--plan-factor", type=int, default=None,
                    help="planning grid = map resolution x this (default: about 0.1 m cells)")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=int(os.environ.get("PORT", 8080)))
    args = ap.parse_args()

    global backend, view_rot
    grid = geo.load_map_yaml(args.map)
    cells = geo.speck_cells(grid.res, args.speck_area)
    if cells > 0:
        grid, n = geo.remove_specks(grid, cells)
        print(f"Cleared {n} isolated obstacle specks (<= {args.speck_area} m^2 = {cells} cells).")
    if args.view_rotation is None:
        view_rot, edge = geo.view_rotation(grid)
        if edge:
            print(f"Longest wall: {edge[2]:.1f} m. Rotating the view {math.degrees(view_rot):.1f} deg to put it at the bottom.")
    else:
        view_rot = math.radians(args.view_rotation)
    factor = args.plan_factor or geo.plan_factor(grid.res)
    backend = MockBackend(grid, geo.downsample(grid, factor))
    app.run(host=args.host, port=args.port, threaded=True, debug=False)


if __name__ == "__main__":
    main()
