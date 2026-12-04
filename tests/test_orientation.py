"""Map-orientation tests on synthetic maps with a known longest wall.

Run from the ui_draft folder:  python -m unittest discover tests -v

Each synthetic map is a polygon room (rectangle, triangle, L-shape, corridor, ...) drawn at a
random angle, offset and resolution, optionally with doorways, furniture, scan specks and
laser-streak noise outside. The test checks that the view rotation lays the polygon's longest
side horizontal, with the room above it.
"""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import geometry as geo  # noqa: E402


def _rot(pts, ang):
    c, s = math.cos(ang), math.sin(ang)
    return [(c * x - s * y, s * x + c * y) for x, y in pts]


def _seg_dist(px, py, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    l2 = dx * dx + dy * dy
    t = np.clip(((px - ax) * dx + (py - ay) * dy) / l2, 0, 1)
    return np.hypot(px - ax - t * dx, py - ay - t * dy), t


def _inside(px, py, poly):
    inside = np.zeros(px.shape, bool)
    n = len(poly)
    for k in range(n):
        (x1, y1), (x2, y2) = poly[k], poly[(k + 1) % n]
        cond = (y1 > py) != (y2 > py)
        xint = (x2 - x1) * (py - y1) / ((y2 - y1) if y2 != y1 else 1e-12) + x1
        inside ^= cond & (px < xint)
    return inside


def make_map(poly, res, angle=0.0, offset=(0.0, 0.0), wall=0.08, doors=(), boxes=(),
             specks=0.0, streaks=0, seed=0):
    """Rasterize a polygon room. doors: (side index, start fraction, width m) gaps in walls.
    boxes: (cx, cy, w, h) furniture in room coordinates (before rotation)."""
    rng = np.random.default_rng(seed)
    wall = max(wall, 1.2 * res)       # a mapped wall is at least one cell thick
    P = [(x + offset[0], y + offset[1]) for x, y in _rot(poly, angle)]
    xs = [p[0] for p in P]
    ys = [p[1] for p in P]
    m = 2.0
    ox, oy = min(xs) - m, min(ys) - m
    W = int((max(xs) - min(xs) + 2 * m) / res)
    H = int((max(ys) - min(ys) + 2 * m) / res)
    jj, ii = np.mgrid[0:H, 0:W]
    px, py = ox + (ii + 0.5) * res, oy + (jj + 0.5) * res
    data = np.full((H, W), geo.UNKNOWN, np.int8)
    data[_inside(px, py, P)] = geo.FREE
    for k in range(len(P)):
        a, b = P[k], P[(k + 1) % len(P)]
        d, t = _seg_dist(px, py, a, b)
        on = d < wall / 2
        side_len = math.hypot(b[0] - a[0], b[1] - a[1])
        for side, f0, width in doors:
            if side == k:
                on &= ~((t * side_len >= f0 * side_len) & (t * side_len <= f0 * side_len + width))
        data[on] = geo.OCC
    for cx, cy, bw, bh in boxes:
        corners = [(cx - bw / 2, cy - bh / 2), (cx + bw / 2, cy - bh / 2), (cx + bw / 2, cy + bh / 2), (cx - bw / 2, cy + bh / 2)]
        Q = [(x + offset[0], y + offset[1]) for x, y in _rot(corners, angle)]
        data[_inside(px, py, Q)] = geo.OCC
    if specks:
        free = np.argwhere(data == geo.FREE)
        pick = free[rng.random(len(free)) < specks]
        data[pick[:, 0], pick[:, 1]] = geo.OCC
    for _ in range(streaks):          # long thin free rays leaking outside, like laser streaks
        j0, i0 = np.argwhere(data == geo.FREE)[rng.integers(0, (data == geo.FREE).sum())]
        ang = rng.uniform(0, 2 * math.pi)
        for step in range(int(rng.uniform(2, 6) / res)):
            j, i = int(j0 + step * math.sin(ang)), int(i0 + step * math.cos(ang))
            if 0 <= j < H and 0 <= i < W and data[j, i] == geo.UNKNOWN:
                data[j, i] = geo.FREE
    return geo.Grid(data, res, (ox, oy)), P


def longest_side(P):
    best = None
    for k in range(len(P)):
        a, b = P[k], P[(k + 1) % len(P)]
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        if best is None or L > best[0] + 1e-9:
            best = (L, a, b)
    return best


def ties(P, L, tol=0.05):
    out = []
    for k in range(len(P)):
        a, b = P[k], P[(k + 1) % len(P)]
        if abs(math.hypot(b[0] - a[0], b[1] - a[1]) - L) < tol * L:
            out.append((a, b))
    return out


class OrientationCase(unittest.TestCase):
    def check(self, grid, P, name, angle_tol=2.0):
        rot, edge = geo.view_rotation(grid)
        self.assertIsNotNone(edge, f"{name}: no wall found")
        c, s = math.cos(rot), math.sin(rot)
        L, _, _ = longest_side(P)
        cx = sum(p[0] for p in P) / len(P)
        cy = sum(p[1] for p in P) / len(P)
        ok = False
        msgs = []
        for a, b in ties(P, L):
            # the chosen side, rotated, must be horizontal and below the room's centroid
            ux, uy = b[0] - a[0], b[1] - a[1]
            ang = math.degrees(math.atan2(s * ux + c * uy, c * ux - s * uy))
            horiz = min(abs(ang) % 180, 180 - abs(ang) % 180)
            v_side = s * (a[0] + b[0]) / 2 + c * (a[1] + b[1]) / 2
            v_cent = s * cx + c * cy
            msgs.append(f"tilt {horiz:.1f} deg, room above: {v_cent > v_side}")
            if horiz < angle_tol and v_cent > v_side:
                ok = True
        self.assertTrue(ok, f"{name}: longest side ({L:.1f} m) not at the bottom; edge found "
                            f"{edge[2]:.2f} m; " + "; ".join(msgs))

    def test_shapes_angles_resolutions(self):
        shapes = {
            "rectangle 8x5": [(0, 0), (8, 0), (8, 5), (0, 5)],
            "triangle 6-8-10": [(0, 0), (8, 0), (0, 6)],
            "L-shape": [(0, 0), (10, 0), (10, 3), (4, 3), (4, 8), (0, 8)],
            "corridor 20x2": [(0, 0), (20, 0), (20, 2), (0, 2)],
            "small room 3x2": [(0, 0), (3, 0), (3, 2), (0, 2)],
            "pentagon": [(0, 0), (7, 0), (8.5, 4), (3.5, 7), (-1.5, 4)],
        }
        for res in (0.03, 0.05, 0.1):
            for deg in (0, 17, 45, 90, 133, -71):
                for name, poly in shapes.items():
                    with self.subTest(shape=name, res=res, angle=deg):
                        g, P = make_map(poly, res, math.radians(deg), offset=(-3.3, 1.7))
                        self.check(g, P, f"{name} res={res} angle={deg}")

    def test_realistic_clutter(self):
        """Doorways, furniture, specks and laser streaks, like a real slam_toolbox map."""
        room = [(0, 0), (12, 0), (12, 7), (0, 7)]
        boxes = [(3, 3, 1.2, 0.8), (8, 2, 0.6, 0.6), (9, 5, 2.0, 0.5), (5.5, 5.5, 0.4, 0.4)]
        doors = [(0, 0.3, 0.9), (0, 0.7, 1.2), (2, 0.5, 0.9), (1, 0.4, 1.0)]
        for res in (0.03, 0.05):
            for seed, deg in enumerate((0, 28, -40, 115)):
                with self.subTest(res=res, angle=deg):
                    g, P = make_map(room, res, math.radians(deg), doors=doors, boxes=boxes,
                                    specks=0.004, streaks=25, seed=seed)
                    g, _ = geo.remove_specks(g, geo.speck_cells(g.res))
                    self.check(g, P, f"cluttered room res={res} angle={deg}")

    def test_random_sweep(self):
        """140 random angles, offsets and resolutions (0.025-0.1 m), half of them cluttered."""
        shapes = [
            [(0, 0), (8, 0), (8, 5), (0, 5)], [(0, 0), (8, 0), (0, 6)],
            [(0, 0), (10, 0), (10, 3), (4, 3), (4, 8), (0, 8)], [(0, 0), (20, 0), (20, 2), (0, 2)],
            [(0, 0), (3, 0), (3, 2), (0, 2)], [(0, 0), (7, 0), (8.5, 4), (3.5, 7), (-1.5, 4)],
            [(0, 0), (6, 0), (6, 5.7), (0, 5.7)],
        ]
        rng = np.random.default_rng(42)
        for trial in range(140):
            poly = shapes[trial % len(shapes)]
            res = [0.025, 0.03, 0.05, 0.08, 0.1][trial % 5]
            deg = float(rng.uniform(-180, 180))
            offset = tuple(rng.uniform(-20, 20, 2))
            kw = {}
            if trial % 2 == 0 and longest_side(poly)[0] > 7:
                kw = dict(doors=[(0, 0.4, 0.9)], boxes=[(2, 1.5, 0.8, 0.5)], specks=0.003, streaks=15, seed=trial)
            with self.subTest(trial=trial, res=res, angle=round(deg)):
                g, P = make_map(poly, res, math.radians(deg), offset=offset, **kw)
                if kw:
                    g, _ = geo.remove_specks(g, geo.speck_cells(res))
                self.check(g, P, f"trial {trial} res={res} angle={deg:.0f}")

    def test_no_walls(self):
        g = geo.Grid(np.full((50, 60), geo.UNKNOWN, np.int8), 0.05, (0, 0))
        self.assertEqual(geo.view_rotation(g), (0.0, None))
        g = geo.Grid(np.zeros((50, 60), np.int8), 0.05, (0, 0))
        self.assertEqual(geo.view_rotation(g), (0.0, None))

    def test_deterministic(self):
        g, _ = make_map([(0, 0), (8, 0), (8, 5), (0, 5)], 0.05, 0.4, specks=0.003, seed=3)
        self.assertEqual(geo.view_rotation(g)[0], geo.view_rotation(g)[0])


if __name__ == "__main__":
    unittest.main()
