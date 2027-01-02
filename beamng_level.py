"""
beamng_level.py - the ground and the solid objects of a BeamNG level, from its own files (Log/82).

A level that comes with BeamNG or was made for it (a zip or a folder, mods included) is driven as
it is: nothing in it is changed and nothing is put into it. BeamNG does not have to run for this.
  * The ground: the level's terrain file (.ter) holds the heights at the corners of a square grid.
    The MPPI's elevation map is a piece of that grid, corner by corner, not resampled
    (Level.ground_map).
  * The obstacles: every solid object the car can neither pass over nor drive under (rocks, poles,
    fences, buildings, tree trunks), as circles for the MPPI's list (CBF). They are taken from the
    collision meshes BeamNG's physics uses: the level's forest files, static objects and prefabs
    (Level.obstacles). Bushes are no obstacle: leaves and branches only hold the car back (PLANTS).
  * Routes: winding paths with no bush on them (Log/90), as track files like those of
    rl_scenarios.py:

        python beamng_level.py johnson_valley --routes 20 --beside rock --slope 0 10
               --x 20 1500 --seed 1 --name jv10k --out data/beamng_rl/tracks/jv_test10

    A route file names the level and lists points of the path (rl_scenarios.route_path) and the
    obstacles near it (reading all objects of a level takes 15 s); the ground is read from the
    level each time.
"""
import argparse
import glob
import json
import math
import os
import re
import struct
import sys
import xml.etree.ElementTree as ET
import zipfile

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

from rl_scenarios import (BODY_L, BODY_W, MAP_MARGIN, PROJ, Ground, clearance, forced_escape,
                          height_at, path_curvature, route_path, write_track)

BNG_HOME = r"D:\BeamNG.tech.v0.38.5.0"   # as in beamng_bridge.py
BNG_USER = r"D:\BeamNg"

with open(os.path.join(PROJ, "config.json"), encoding="utf-8") as _f:
    _CFG = json.load(_f)
_CAR = _CFG["CAR_ON_GROUND"]
# How steep the lane of a route may be, uphill and to the side [m/m]: what the car drove in BeamNG
# (Log/78: it climbed 16 degrees and held on a side slope of 25). A rule for picking routes only:
# the MPPI has no such limit, it pays for the slope (Log/96).
MAX_CLIMB, MAX_ROLL = math.tan(math.radians(16)), math.tan(math.radians(25))
# What stands higher above the ground than this [m] is an obstacle. Measured on hard rocks in BeamNG
# (Log/85): the car passed over 10 cm without trouble, but a rock of 15 cm at the foot of a descent
# caught its front bumper and stopped it. What stays above CAR_TOP [m] is none (branches, roofs).
PASS_OVER = 0.10
CAR_TOP = 1.8
LIST_REACH = 6.0         # obstacles whose edge is this close to the path go into the list [m]


# ---------------------------------------------------------------- the level's files
class LevelFiles:
    """A level's files as BeamNG sees them, whatever the letters' case: the user folder and its
    mods first, then the game's own level, then the shapes all levels share."""

    def __init__(self, level):
        self.where = {}                           # path in lower case -> (zip or folder, name in it)
        inside = f"levels/{level}/".lower()
        user = os.path.join(BNG_USER, "current")
        for src in ([user] + sorted(glob.glob(os.path.join(user, "mods", "unpacked", "*")))
                    + sorted(glob.glob(os.path.join(user, "mods", "**", "*.zip"), recursive=True))
                    + [os.path.join(BNG_HOME, "content", "levels", f"{level}.zip")]):
            self._add(src, inside)
        if not self.where:
            raise SystemExit(f"no BeamNG level {level!r} in {BNG_HOME} or in the mods of {user}")
        for src in ("art_shapes.zip", os.path.join("assets", "meshes.zip")):
            self._add(os.path.join(BNG_HOME, "content", src), "")

    def _add(self, src, inside):
        if src.lower().endswith(".zip"):
            if not os.path.exists(src):
                return
            src = zipfile.ZipFile(src)
            names = [n for n in src.namelist() if not n.endswith("/")]
        else:
            top = os.path.join(src, *inside.strip("/").split("/"))
            names = [os.path.relpath(os.path.join(d, f), src).replace("\\", "/")
                     for d, _, files in os.walk(top) for f in files]
        for n in names:
            if n.lower().startswith(inside):
                self.where.setdefault(n.lower(), (src, n))

    def __contains__(self, path):
        return path.lstrip("/").lower() in self.where

    def read(self, path):
        src, name = self.where[path.lstrip("/").lower()]
        if isinstance(src, str):
            with open(os.path.join(src, name), "rb") as f:
                return f.read()
        return src.read(name)

    def ending(self, *ends):
        return sorted(p for p in self.where if p.endswith(ends) and p.startswith("levels/"))


# ---------------------------------------------------------------- shapes (.dae)
_NS = "{http://www.collada.org/2005/11/COLLADASchema}"
_COLLISION = re.compile(r"(?i)col.*-\d+$|col_?l?mesh")     # Colmesh-1, wall_Colmesh-1, Col-1
# The materials of leaves and branches in BeamNG's collision meshes: no obstacle (Log/84). BeamNG
# treats them as a thick fluid: on flat ground the car got through 27 of the 29 times it drove
# into a bush, on a climb of more than 5 deg most of them stopped it, with more throttle too (its
# wheels spin, Log/87).
PLANTS = ("leaves_thin", "leaves_strong", "branches_strong")


def _node_matrix(node):
    M = np.eye(4)
    for t in node:
        v = np.array(t.text.split(), dtype=float) if t.text and t.text.strip() else None
        kind, A = t.tag.replace(_NS, ""), np.eye(4)
        if kind == "matrix":
            A = v.reshape(4, 4)
        elif kind == "translate":
            A[:3, 3] = v
        elif kind == "scale":
            A[:3, :3] = np.diag(v)
        elif kind == "rotate":                              # axis, angle [deg]
            (x, y, z), a = v[:3] / np.linalg.norm(v[:3]), math.radians(v[3])
            K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
            A[:3, :3] += math.sin(a) * K + (1.0 - math.cos(a)) * (K @ K)
        else:
            continue
        M = M @ A
    return M


def _mesh_triangles(geometry, plants=(), of_plants=False):
    """The triangles (n, 3, 3) of a <geometry> without, or only, those of the materials (symbols)
    plants; polygons are cut into fans."""
    mesh, src, out = geometry.find(_NS + "mesh"), {}, []
    if mesh is None:
        return np.zeros((0, 3, 3))
    pos_id = next(i.get("source")[1:] for i in mesh.find(_NS + "vertices").findall(_NS + "input")
                  if i.get("semantic") == "POSITION")
    for s in mesh.findall(_NS + "source"):
        if s.get("id") == pos_id:
            text = s.find(_NS + "float_array").text or ""
            src = np.array(text.split(), dtype=float).reshape(-1, 3)
    for q in mesh.findall(_NS + "triangles") + mesh.findall(_NS + "polylist"):
        inputs, p = q.findall(_NS + "input"), q.find(_NS + "p")
        if p is None or not p.text or (q.get("material") in plants) != of_plants:
            continue
        width = 1 + max(int(i.get("offset")) for i in inputs)
        at = next(int(i.get("offset")) for i in inputs if i.get("semantic") == "VERTEX")
        idx = np.array(p.text.split(), dtype=int).reshape(-1, width)[:, at]
        counts = q.find(_NS + "vcount")
        if counts is None:
            out.append(src[idx.reshape(-1, 3)])
            continue
        counts = np.array(counts.text.split(), dtype=int)
        first = np.concatenate([[0], np.cumsum(counts)[:-1]])
        for n in np.unique(counts[counts >= 3]):
            f = first[counts == n]
            out += [src[np.stack([idx[f], idx[f + j], idx[f + j + 1]], axis=1)] for j in range(1, n - 1)]
    return np.concatenate(out) if out else np.zeros((0, 3, 3))


def read_dae(data):
    """A .dae file's triangles [m], z up: (the collision mesh's without its leaves and branches, or
    None if the shape has no collision mesh; the visible mesh's; those leaves and branches)."""
    root = ET.fromstring(data)
    unit = root.find(f"{_NS}asset/{_NS}unit")
    up = root.find(f"{_NS}asset/{_NS}up_axis")
    base = np.eye(4) * float(unit.get("meter", 1.0) if unit is not None else 1.0)
    base[3, 3] = 1.0
    if up is not None and up.text.strip() == "Y_UP":
        base = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1.0]]) @ base
    geometry = {g.get("id"): g for g in root.iter(_NS + "geometry")}
    material = {m.get("id"): (m.get("name") or "").lower() for m in root.iter(_NS + "material")}
    solid, plant, seen, cache = [], [], {}, {}

    def walk(node, M, name):
        own = node.get("name") or ""
        if _COLLISION.search(own) or re.search(r"[^.\d]\d+$", own):     # else its parent's name counts:
            name = own                                       # the mesh may sit in an inner node ("Object.001")
        M = M @ _node_matrix(node)
        for i in node.findall(_NS + "instance_geometry"):
            gid, hits = i.get("url")[1:], bool(_COLLISION.search(name))
            if (gid, hits) not in cache:
                p = {m.get("symbol") for m in i.iter(_NS + "instance_material")
                     if hits and material.get(m.get("target")[1:]) in PLANTS}
                cache[gid, hits] = (_mesh_triangles(geometry[gid], p),
                                    _mesh_triangles(geometry[gid], p, True) if p else none)
            t, soft = (c @ M[:3, :3].T + M[:3, 3] for c in cache[gid, hits])
            if hits:
                solid.append(t)
                plant.append(soft)
            else:                                            # by level of detail: name's last number
                size = re.search(r"(\d+)$", name)
                seen.setdefault(int(size.group(1)) if size else 10 ** 6, []).append(t)
        for c in node.findall(_NS + "node"):
            walk(c, M, name)

    none = np.zeros((0, 3, 3))
    for scene in root.iter(_NS + "visual_scene"):
        for n in scene.findall(_NS + "node"):
            walk(n, base, "")
    return (np.concatenate(solid) if solid else None,
            np.concatenate(seen[max(seen)]) if seen else none,
            np.concatenate(plant) if plant else none)


def surface_points(T, step):
    """Points on the triangles T (n, 3, 3), at most step [m] apart."""
    if not len(T):
        return np.zeros((0, 3))
    n = np.maximum(1, np.ceil(np.linalg.norm(T - np.roll(T, 1, axis=1), axis=2).max(axis=1) / step))
    out = []
    for m in np.unique(n).astype(int):
        i, j = np.meshgrid(np.arange(m + 1), np.arange(m + 1))
        a, b = (q[i + j <= m][None, :, None] / m for q in (i, j))
        t = T[n == m][:, :, None, :]
        out.append((t[:, 0] + a * (t[:, 1] - t[:, 0]) + b * (t[:, 2] - t[:, 0])).reshape(-1, 3))
    P = np.concatenate(out)
    return P[np.unique(np.round(P / (0.5 * step)).astype(np.int64), axis=0, return_index=True)[1]]


# ---------------------------------------------------------------- footprints as circles
_DIRS = np.stack([np.cos(np.arange(64) * math.pi / 32), np.sin(np.arange(64) * math.pi / 32)])


def _around(q):
    """(circle around the points q, area of their convex outline)"""
    hull = q[np.argmax(q @ _DIRS, axis=0)]                   # the outline: farthest in 64 directions
    x, y = hull.T
    c = hull.mean(axis=0)
    for i in range(1, 40):                                   # smallest enclosing circle, within 2 %
        c = c + (hull[np.argmax(((hull - c) ** 2).sum(axis=1))] - c) / (i + 1)
    return ((c[0], c[1], float(np.sqrt(((q - c) ** 2).sum(axis=1).max()))),
            0.5 * abs(float(np.sum(x * np.roll(y, -1) - y * np.roll(x, -1)))))


def cover(q, cell):
    """Circles (x, y, r) that cover the footprint points q (cell [m] = how far apart they may be):
    one per connected piece, more for a long one (a fence), so that no circle is mostly empty."""
    lo = np.floor(q.min(axis=0) / cell).astype(int) - 1
    at = np.floor(q / cell).astype(int) - lo
    grid = np.zeros(at.max(axis=0) + 2, dtype=bool)
    grid[at[:, 0], at[:, 1]] = True
    piece = ndimage.label(grid, np.ones((3, 3)))[0][at[:, 0], at[:, 1]]
    out, todo = [], [q[piece == k] for k in range(1, piece.max() + 1)]
    while todo:
        p = todo.pop()
        circle, area = _around(p)
        if circle[2] <= 0.35 or area >= 0.5 * math.pi * circle[2] ** 2:
            out.append(circle)
            continue
        axis = np.linalg.svd(p - p.mean(axis=0), full_matrices=False)[2][0]     # cut it in half
        along = p @ axis
        first = along <= 0.5 * (along.min() + along.max())
        todo += [p[first], p[~first]]
    return out


# ---------------------------------------------------------------- the level
class Level:
    """A BeamNG level: its ground, and the solid objects on it (read at the first use)."""

    def __init__(self, name):
        self.files, self.name = LevelFiles(name), name
        self._entries, self._forest, blocks = [], False, []     # static objects and prefabs
        for f in self.files.ending("items.level.json"):
            for o in self._lines(f):
                if o.get("class") == "TerrainBlock":
                    blocks.append(o)
                elif o.get("class") == "Forest":            # without it the forest files are not used
                    self._forest = True
                elif o.get("class") in ("TSStatic", "Prefab") and not o.get("hidden"):
                    self._entries.append(o)
        if not blocks:
            raise SystemExit(f"level {name!r}: no terrain block in its items.level.json files")
        t = blocks[0]
        raw = self.files.read(t["terrainFile"])             # version, size, heights, layers, ...
        n = struct.unpack_from("<I", raw, 1)[0]
        self.res = float(t.get("squareSize", 1.0))          # corners this far apart [m]
        self.x0, self.y0, self.z0 = (float(v) for v in t["position"])
        self.step = float(t.get("maxHeight", 2048.0)) / 65535.0     # metres per count
        self.raw = np.frombuffer(raw, "<u2", n * n, 5).reshape(n, n).T      # [x, y]
        self.hole = np.frombuffer(raw, "u1", n * n, 5 + 2 * n * n).reshape(n, n).T == 255
        self._objects, self._shapes = None, {}

    # ------------------------------------------------------------ the ground
    def height(self, x, y):
        """The ground's height [m, world] at world points, between the terrain's corners."""
        n = len(self.raw)
        i, j = (np.clip((np.asarray(v, dtype=float) - v0) / self.res, 0, n - 1.001)
                for v, v0 in ((x, self.x0), (y, self.y0)))
        a, b = i.astype(int), j.astype(int)
        f, g, H = i - a, j - b, self.raw
        return self.z0 + self.step * (
            (1 - f) * (1 - g) * H[a, b] + f * (1 - g) * H[a + 1, b]
            + (1 - f) * g * H[a, b + 1] + f * g * H[a + 1, b + 1])

    def corner(self, x, y):
        """(i, j) of the terrain corner nearest to a world point."""
        return int(round((x - self.x0) / self.res)), int(round((y - self.y0) / self.res))

    def corner_xy(self, i, j):
        return self.x0 + i * self.res, self.y0 + j * self.res

    def ground_map(self, path, start):
        """The MPPI's elevation map around a path that begins at the world point start, a corner of
        the terrain: the terrain's own heights at its own corners. The MPPI's x runs along the
        world's -y and its y along +x (beamng_cars.to_world), so the grid only has to be turned.
        Heights from the ground at the start, which lies at ground.z0 in the world."""
        i0, j0 = self.corner(*start)
        if math.dist(self.corner_xy(i0, j0), start) > 0.01:
            raise ValueError(f"{self.name}: the start {start} is no corner of the terrain")
        lo = np.floor((path.rows[:, :2].min(axis=0) - MAP_MARGIN) / self.res).astype(int)
        hi = np.ceil((path.rows[:, :2].max(axis=0) + MAP_MARGIN) / self.res).astype(int)
        i, j = i0 + np.arange(lo[1], hi[1] + 1), j0 - np.arange(lo[0], hi[0] + 1)
        if min(i[0], j[-1]) < 0 or max(i[-1], j[0]) >= len(self.raw):
            raise ValueError(f"{self.name}: the path leaves the terrain")
        if self.hole[np.ix_(i, j)].any():
            raise ValueError(f"{self.name}: a hole in the terrain near the path")
        zero = int(self.raw[i0, j0])
        h = (self.raw[np.ix_(i, j)].astype(int) - zero) * self.step
        return Ground(h, float(lo[0] * self.res), float(lo[1] * self.res), self.res,
                      self.z0 + zero * self.step)

    # ------------------------------------------------------------ the objects
    def _lines(self, path):
        for q in self.files.read(path).decode("utf-8", "ignore").splitlines():
            if q.strip():
                yield json.loads(q)

    def _prefab(self, o):
        """The static objects of a prefab, placed as the prefab is."""
        name = o.get("fileName") or o.get("filename") or ""
        name = name if name in self.files else name + ".json"
        if name not in self.files:
            return
        R0 = np.array(o.get("rotationMatrix", np.eye(3)), dtype=float).reshape(3, 3)
        s0, p0 = (np.array(o.get(k, d), dtype=float) for k, d in (("scale", (1, 1, 1)), ("position", (0, 0, 0))))
        if name.lower().endswith(".json"):
            parts = [q for q in self._lines(name) if q.get("class") == "TSStatic"]
        else:                                                # TorqueScript: new TSStatic() { key = "value"; }
            text = self.files.read(name).decode("utf-8", "ignore")
            parts = []
            for body in re.findall(r"new TSStatic\([^)]*\)\s*\{(.*?)\n\s*\};", text, re.S):
                q = dict(re.findall(r'(\w+)\s*=\s*"([^"]*)"', body))
                for k in ("position", "rotationMatrix", "scale"):
                    if k in q:                               # read like C's scanf: "0.66-0.0" is two numbers
                        q[k] = [float(v) for v in re.findall(
                            r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?", q[k])]
                parts.append(q)
        for q in parts:
            if q.get("hidden") in (True, "1", "true"):
                continue
            R = np.array(q.get("rotationMatrix", np.eye(3)), dtype=float).reshape(3, 3)
            p = np.array(q.get("position", (0, 0, 0)), dtype=float)
            yield dict(q, position=(s0 * p) @ R0 + p0, rotationMatrix=R @ R0,
                       scale=s0 * np.array(q.get("scale", (1, 1, 1)), dtype=float))

    def _load_objects(self):
        shape, pos, rot, scale = [], [], [], []

        def put(name, visible, p, R, s):
            shape.append((name.lstrip("/").lower(), visible)); pos.append(p); rot.append(R); scale.append(s)

        for o in self._entries:
            for q in (self._prefab(o) if o["class"] == "Prefab" else (o,)):
                kind = q.get("collisionType") or "Collision Mesh"
                if kind != "None" and "shapeName" in q:
                    put(q["shapeName"], kind.startswith("Visible"), q.get("position", (0, 0, 0)),
                        q.get("rotationMatrix", (1, 0, 0, 0, 1, 0, 0, 0, 1)), q.get("scale", (1, 1, 1)))
        items = {}
        for f in self.files.ending("itemdata.json"):
            items.update(json.loads(self.files.read(f)))
        for f in self.files.ending(".forest4.json") if self._forest else ():
            for q in self._lines(f):
                if q["type"] in items:
                    s = q.get("scale", 1.0)
                    put(items[q["type"]]["shapeFile"], False, q["pos"], q["rotationMatrix"], (s, s, s))
        kinds = {k: i for i, k in enumerate(dict.fromkeys(shape))}
        R = np.array([np.asarray(r, dtype=float).ravel() for r in rot]).reshape(-1, 3, 3)
        s = np.array(scale, dtype=float).reshape(-1, 3)
        self._kinds, self._objects = list(kinds), dict(
            kind=np.array([kinds[k] for k in shape], dtype=int), A=s[:, :, None] * R,   # p -> p @ A + pos
            pos=np.array(pos, dtype=float).reshape(-1, 3), scale=s.max(axis=1))
        side, up = np.array([self.shape(k)["reach"] for k in range(len(self._kinds))]).reshape(-1, 2).T
        k, tilt = self._objects["kind"], np.hypot(R[:, 2, 0], R[:, 2, 1])
        self._objects["reach"] = (side[k] + tilt * up[k]) * self._objects["scale"]

    @property
    def objects(self):
        if self._objects is None:
            self._load_objects()
        return self._objects

    def shape(self, k):
        """Shape k: its name, whether BeamNG's physics knows it (solid), its triangles, points on
        its surface and how far it reaches from its origin, sideways and up or down. Without a
        collision mesh the car passes through what it looks like; the visible mesh is kept to tell
        where it stands."""
        if k not in self._shapes:
            path, visible = self._kinds[k]
            T, solid, plant = np.zeros((0, 3, 3)), True, np.zeros((0, 3, 3))
            if path in self.files:
                col, vis, plant = read_dae(self.files.read(path))
                T, solid = (vis, True) if visible else (vis, False) if col is None else (col, True)
            size = float(np.ptp(T.reshape(-1, 3), axis=0).max()) if len(T) else 0.0
            step = float(np.clip(size / 80.0, 0.06, 0.25))
            self._shapes[k] = dict(
                name=os.path.splitext(os.path.basename(path))[0], solid=solid, tri=T, size=size,
                step=step, missing=path not in self.files,
                points=surface_points(T, step) if size < 30.0 else None,
                plant=surface_points(plant, 0.1),
                reach=(np.hypot(T[..., 0], T[..., 1]).max(), np.abs(T[..., 2]).max()) if len(T) else (0, 0))
        return self._shapes[k]

    def footprint(self, i, box):
        """Object i: circles [x, y, r] (world) over the part of it that stands in the car's way.
        Empty if the car passes over it or under it. box = (x_lo, y_lo, x_hi, y_hi): a very large
        object is looked at only there."""
        o, s = self.objects, self.shape(self.objects["kind"][i])
        step = s["step"] * o["scale"][i]
        if s["points"] is not None:
            P = s["points"] @ o["A"][i] + o["pos"][i]
        else:
            T = s["tri"] @ o["A"][i] + o["pos"][i]
            near = ((T[..., 0].max(axis=1) > box[0]) & (T[..., 0].min(axis=1) < box[2])
                    & (T[..., 1].max(axis=1) > box[1]) & (T[..., 1].min(axis=1) < box[3]))
            P = surface_points(T[near], step)
            P = P[(P[:, 0] > box[0]) & (P[:, 0] < box[2]) & (P[:, 1] > box[1]) & (P[:, 1] < box[3])]
        h = P[:, 2] - self.height(P[:, 0], P[:, 1])
        in_way = (h > 0.03) & (h < CAR_TOP)
        if not (h[in_way] > PASS_OVER).any():
            return []
        return cover(P[in_way, :2], max(0.15, 1.5 * step))

    def rough_circles(self, x_range, y_range):
        """Every solid object of a part of the level that stands in the car's way, as one circle
        from a few points of its surface: (circles (m, 3), their object numbers). Quick, for
        choosing lines; very large objects are left out."""
        o, circles, number = self.objects, [], []
        (x, y), kind = o["pos"][:, :2].T, o["kind"]
        inside = (x > x_range[0]) & (x < x_range[1]) & (y > y_range[0]) & (y < y_range[1])
        for k in range(len(self._kinds)):
            P, i = self.shape(k)["points"], np.flatnonzero(inside & (kind == k))
            if P is None or not len(P) or not len(i) or not self.shape(k)["solid"]:
                continue
            P = P[::1 + len(P) // 60] @ o["A"][i] + o["pos"][i, None]           # (objects, points, 3)
            h = P[..., 2] - self.height(P[..., 0], P[..., 1])
            in_way = (h > 0.03) & (h < CAR_TOP)
            tall = (in_way & (h > PASS_OVER)).any(axis=1)
            P, in_way = P[tall, :, :2], in_way[tall]
            lo, hi = (np.where(in_way[..., None], P, v) for v in (np.inf, -np.inf))
            c = 0.5 * (lo.min(axis=1) + hi.max(axis=1))
            r = np.where(in_way, np.hypot(*np.moveaxis(P - c[:, None], 2, 0)), 0.0).max(axis=1)
            circles.append(np.c_[c, r]); number.append(i[tall])
        return np.concatenate(circles), np.concatenate(number)

    def bush_on(self, line):
        """Whether leaves or branches stand in the car's way along a line (n, 2) of world points
        close together, or up to 3 m before or beyond it."""
        ends = [line[a] + np.arange(0.2, 3.1, 0.2)[:, None] * (line[a] - line[b])
                / math.dist(line[a], line[b]) for a, b in ((0, 1), (-1, -2))]
        way, o = cKDTree(np.concatenate([line, *ends])), self.objects
        near = np.flatnonzero(((o["pos"][:, :2] > line.min(axis=0) - 10.0)
                               & (o["pos"][:, :2] < line.max(axis=0) + 10.0)).all(axis=1))
        away = way.query(o["pos"][near, :2])[0]
        for i in near[np.argsort(away)][:np.sum(away < 10.0)]:                  # the nearest first
            P = self.shape(o["kind"][i])["plant"]
            if len(P):
                P = P @ o["A"][i] + o["pos"][i]
                h = P[:, 2] - self.height(P[:, 0], P[:, 1])
                if ((h > PASS_OVER) & (h < CAR_TOP) & (way.query(P[:, :2])[0] < 0.5 * BODY_W)).any():
                    return True
        return False

    def obstacles(self, line, reach=LIST_REACH):
        """What stands within reach [m] of a line (n, 2) of world points: (circles (m, 3), their
        objects' names, whether they are solid)."""
        o, (x, y) = self.objects, np.asarray(line, dtype=float).T
        far = o["reach"] + reach
        box = (x.min() - reach, y.min() - reach, x.max() + reach, y.max() + reach)
        near = np.flatnonzero((o["pos"][:, 0] > x.min() - far) & (o["pos"][:, 0] < x.max() + far)
                              & (o["pos"][:, 1] > y.min() - far) & (o["pos"][:, 1] < y.max() + far))
        out, names, solid = [], [], []
        for i in near:
            if np.hypot(x - o["pos"][i, 0], y - o["pos"][i, 1]).min() > far[i]:
                continue
            for c in self.footprint(i, box):
                if np.hypot(x - c[0], y - c[1]).min() - c[2] < reach:
                    s = self.shape(o["kind"][i])
                    out.append(c); names.append(s["name"]); solid.append(s["solid"])
        return np.array(out, dtype=float).reshape(-1, 3), names, np.array(solid, dtype=bool)


_LEVELS = {}


def get_level(name):
    """The level, read once per process."""
    if name not in _LEVELS:
        _LEVELS[name] = Level(name)
    return _LEVELS[name]


# ---------------------------------------------------------------- routes
LENGTH = (70.0, 170.0)       # route length [m], as in Value Function-Guided MPPI (Log/51)
RADIUS = (15.0, 40.0)        # radius of a route's bends [m]; our own oval's bends have 15
TURN = (30.0, 100.0)         # how far one bend turns [deg]
HEADING = 60.0               # a route's heading stays within this of its main direction [deg]
STRAIGHT = 15.0              # straight road between two bends: at most this [m]
EASE = 10                    # a bend begins and ends over this length [m], not at once
POINTS = 3.0                 # a route's file lists a point of its path about this often [m]
GAP = (0.3, 1.3)             # the chosen object's edge from the line [m]
# No obstacle pushes the car farther off the line [m] than this, and than that on the outside of a
# bend, where the MPPI gets stuck sooner (ScenarioGenerator, Log/22)
MAX_ESCAPE, MAX_ESCAPE_OUTSIDE = 0.7, 0.25
LANE = 2.5                   # a way for the car exists this close to the line [m]
MIN_BESIDE = 3               # so many of the wanted objects stand at most LANE beside the line
START_SLOPE = 5.0            # steepest ground at the start [deg]
CLEAR_START = 8.0            # no obstacle in the car's way this far from the start [m]
APART = 40.0                 # two routes' middles are at least this far apart [m]
EDGE = 20.0                  # routes stay this far inside the terrain [m]


def to_mppi(start, x, y):
    """World points in the MPPI frame of a car starting at start (beamng_cars.to_world, inverse)."""
    return start[1] - y, x - start[0]


def ground_under_car(ground, x, y, yaw):
    """The car standing with its four wheels on an elevation map, as in every rollout
    (mppi_core.cu body_on_ground, impassable): pitch and roll [m/m], and whether its underside
    digs into the ground. x, y, yaw: arrays."""
    x, y, yaw = np.broadcast_arrays(x, y, yaw)
    c, s = np.cos(yaw), np.sin(yaw)

    def at(a, b):                                             # a metres ahead, b to the left
        return height_at(ground, x + a * c - b * s, y + a * s + b * c)
    (front, rear), half = _CAR["axles"], 0.5 * _CAR["track"]
    fl, fr, rl, rr = (at(a, b) for a in (front, rear) for b in (half, -half))
    pitch = 0.5 * (fl + fr - rl - rr) / (front - rear)
    roll = 0.5 * (fl + rl - fr - rr) / (2.0 * half)
    z = 0.5 * (rl + rr) - pitch * rear
    gap = np.min([z + pitch * a + roll * b + h - at(a, b) for a, b, h in _CAR["underbody"]], axis=0)
    return {"pitch": pitch, "roll": roll, "impassable": gap < -_CAR["max_scrape"]}


def lane_width_needed(ground, path, circles):
    """How far from the path [m] the car has to go to get from the start to the goal: the smallest
    of 0, 0.5 .. LANE + 0.5 that leaves it a way (more than LANE: none). The car's middle on a grid
    of places along and beside the path, heading as the path; closed where its underside digs
    in, where it is too steep (MAX_CLIMB, MAX_ROLL) or its body touches an obstacle; it moves
    sideways 0.25 m per metre. A rule for picking routes only: the car is never told about it."""
    d = np.arange(-LANE, LANE + 0.01, 0.25)
    k = np.searchsorted(path.s, np.arange(0.0, path.s[-1], 0.5))
    x, y = (path.rows[k, a, None] + d * path.normals[k, a, None] for a in (0, 1))
    yaw = path.rows[k, 2, None]
    stands = ground_under_car(ground, x, y, yaw)
    closed = (stands["impassable"] | (stands["pitch"] > MAX_CLIMB) | (np.abs(stands["roll"]) > MAX_ROLL)
              | (clearance(x, y, yaw, circles) < 0.0))
    for half in np.arange(0.0, LANE + 0.01, 0.5):
        inside = np.abs(d) <= half + 0.01
        at = inside & (np.abs(d) < 0.01) & ~closed[0]
        for t in range(1, len(k)):
            if t % 2 == 0:
                at = at | np.r_[False, at[:-1]] | np.r_[at[1:], False]
            at = at & inside & ~closed[t]
        if at.any():
            return float(half)
    return LANE + 0.5


def slope_map(level):
    """Slope of the ground [deg] at every corner of the terrain, over about the wheels' distances."""
    H, k = level.raw.astype(np.float32) * level.step, max(1, int(round(1.1 / level.res)))
    gx, gy = ((np.roll(H, -k, a) - np.roll(H, k, a)) / (2 * k * level.res) for a in (0, 1))
    return np.degrees(np.arctan(np.hypot(gx, gy)))


def winding(rng, length):
    """A random winding line: its points every metre (n, 2), from (0, 0), and its headings there
    [rad]. Bends of the sizes above, one after the other, to both sides."""
    bends, now, cut = [], rng.uniform(-HEADING, HEADING), int(rng.integers(0, 30))
    first = math.radians(now)
    while len(bends) < cut + length + EASE:
        to, r = rng.uniform(-HEADING, HEADING), rng.uniform(*RADIUS)
        if TURN[0] <= abs(to - now) <= TURN[1]:
            bends += [math.copysign(1.0 / r, to - now)] * round(math.radians(abs(to - now)) * r)
            bends += [0.0] * int(rng.integers(0, STRAIGHT + 1))
            now = to
    yaw = first + np.cumsum(ndimage.uniform_filter1d(np.array(bends), EASE))[cut:cut + int(round(length)) + 1]
    mid = 0.5 * (yaw[1:] + yaw[:-1])
    return np.r_[np.zeros((1, 2)), np.cumsum(np.stack([np.cos(mid), np.sin(mid)], axis=1), axis=0)], yaw


def lines_past(level, rng, steep, circles, tree, ok, length, slope, box, count=10000):
    """Of count random winding lines past the circles ok (rough_circles, sorted by x): those that stay
    inside box = (x_lo, y_lo, x_hi, y_hi), run over ground of about that slope [deg], into no obstacle
    and beside at least MIN_BESIDE of the circles ok: [(n, 2)], world points 1 m apart, the first at
    a corner of the terrain. steep = slope_map(level), tree = cKDTree of the circles' middles."""
    shapes, yaws = (np.array(q) for q in zip(*(winding(rng, length) for _ in range(count // 50))))
    i, j, n = rng.choice(ok, count), rng.integers(len(shapes), size=count), shapes.shape[1]
    k = rng.integers(int(0.2 * n), int(0.8 * n), count)        # line j passes circle i at its point k,
    a = rng.uniform(-math.pi, math.pi, count)                  # heading a there
    c, s = np.cos(a - yaws[j, k]), np.sin(a - yaws[j, k])
    turn = np.stack([np.stack([c, s], axis=1), np.stack([-s, c], axis=1)], axis=1)     # (count, 2, 2)
    side = rng.choice([-1.0, 1.0], count) * (circles[i, 2] + rng.uniform(*GAP, count))
    first = (circles[i, :2] + side[:, None] * np.stack([-np.sin(a), np.cos(a)], axis=1)
             - (shapes[j, k][:, None] @ turn)[:, 0])
    corner = np.array([level.x0, level.y0])
    start = corner + np.round((first - corner) / level.res) * level.res
    left = np.arange(count)                                    # of these: their start, a quick look, all
    for step, share, lowest, highest in ((n, 50, 0.0, START_SLOPE), (10, 50, 0.0, slope[1]), (1, 95, *slope)):
        lines = start[left, None] + shapes[j[left], ::step] @ turn[left]
        inside = ((lines > box[:2]) & (lines < box[2:])).all(axis=(1, 2))
        left, lines = left[inside], lines[inside]
        p = np.round((lines - corner) / level.res).astype(int)
        s95 = np.percentile(steep[p[..., 0], p[..., 1]], share, axis=1)
        good = (s95 >= 0.8 * lowest) & (s95 < 1.2 * highest)
        left, lines = left[good], lines[good]
    away, which = tree.query(lines[:, ::4], distance_upper_bound=2.0)   # which = len(circles): none
    lines = lines[(away - np.append(circles[:, 2], 0.0)[which] > 0.5 * BODY_W - MAX_ESCAPE).all(axis=1)]
    out, widest, wanted = [], circles[:, 2].max() + LANE, np.zeros(len(circles), dtype=bool)
    wanted[ok] = True
    for line in lines:
        lo, hi = line.min(axis=0) - widest, line.max(axis=0) + widest
        near = np.arange(*np.searchsorted(circles[:, 0], (lo[0], hi[0])))
        near = near[(circles[near, 1] > lo[1]) & (circles[near, 1] < hi[1])]
        gap = np.hypot(*(circles[near, None, :2] - line).T).min(axis=0) - circles[near, 2]
        if gap.min() > 0.5 * BODY_W - MAX_ESCAPE and (wanted[near] & (gap < LANE)).sum() >= MIN_BESIDE:
            out.append(line)
    return out


def try_route(level, line, slope):
    """The route along a line (lines_past) looked at closely: a dict for write_track, or None if it
    does not fit."""
    n = len(line) - 1
    points = np.round(line[np.round(np.linspace(0, n, round(n / POINTS) + 1)).astype(int)], 3)
    points[0] = start = np.round(line[0], 5)                   # a corner of the terrain
    path = route_path(points)
    (x, y), bend = path.rows[:, :2].T, path_curvature(path.rows, path.s)     # bend: 1/radius, left > 0
    if np.abs(bend).max() > 1.0 / RADIUS[0]:
        return None                                           # the curve bends sharper at an end
    ground = level.ground_map(path, start)
    k = np.searchsorted(path.s, np.arange(0.0, path.s[-1], 0.5))
    car = ground_under_car(ground, *path.rows[k, :3].T)
    steep = np.degrees(np.arctan(np.hypot(car["pitch"], car["roll"])))
    s95 = float(np.percentile(steep, 95))
    if not slope[0] <= s95 < slope[1] or steep[0] > START_SLOPE:
        return None
    if level.bush_on(np.stack([start[0] + y, start[1] - x], axis=1)):
        return None                                           # on a climb it would hold the car (Log/87)
    # The path goes straight on before its start and beyond its goal: what stands there is in the way too
    more = np.arange(0.2, LIST_REACH, 0.2)[:, None]
    before, after = (np.array([np.cos(w), np.sin(w)]) for w in path.rows[[0, -1], 2])
    way = np.concatenate([-more[::-1] * before, path.rows[:, :2], path.rows[-1, :2] + more * after])
    normals, bend = np.pad(path.normals, ((len(more),) * 2, (0, 0)), "edge"), np.pad(bend, len(more))
    for reach in (0.5 * BODY_W - MAX_ESCAPE, LIST_REACH):     # first only what is on the line itself
        found, names, solid = level.obstacles(line, reach)
        mx, my = to_mppi(start, found[:, 0], found[:, 1])
        to = np.stack([mx, my], axis=1)[:, None] - way        # from every point of the path
        side = np.hypot(to[..., 0], to[..., 1])
        at = side.argmin(axis=1)                              # the point beside the obstacle
        side = side.min(axis=1)
        left = np.sign((to[np.arange(len(at)), at] * normals[at]).sum(axis=1))
        for r, d, b in zip(found[:, 2], side, left * bend[at]):
            outside = b < -0.5 / RADIUS[1]                     # its outside is the other side
            if (forced_escape(1.0 / max(abs(b), 1e-9), outside, BODY_W, BODY_L) - (d - r)
                    > (MAX_ESCAPE_OUTSIDE if outside else MAX_ESCAPE)):
                return None                                   # the line itself is blocked
    if ((np.hypot(mx, my) - found[:, 2] < CLEAR_START) & (side - found[:, 2] < 0.5 * BODY_W + 0.3)).any():
        return None                                           # no room at the start
    if (~solid & (side - found[:, 2] < LANE + BODY_W)).any():
        return None                                           # things the car would drive through
    circles = np.stack([mx, my, found[:, 2]], axis=1)[solid]
    need = lane_width_needed(ground, path, circles)
    if need > LANE:
        return None
    in_lane = side[solid] - circles[:, 2] < LANE
    return {"level": level.name, "path": points.tolist(), "length": round(float(path.s[-1]), 1),
            "radius": round(float(1.0 / np.abs(bend).max()), 1), "slope_deg": round(s95, 1), "lane": need,
            "beside": [n for n, q in zip(np.array(names, dtype=object)[solid], in_lane) if q],
            "obstacle_names": [n for n, q in zip(names, solid) if q],
            "obstacles": [[round(float(v), 3) for v in c] for c in circles]}


def pick_routes(level, count, beside, slope, x_range, seed):
    """count winding routes past objects whose shape's name contains beside, on ground of that slope;
    their lengths evenly spread over LENGTH. The longest first: few places have room for them."""
    rng, size = np.random.default_rng(seed), (len(level.raw) - 1) * level.res
    x_lo, x_hi = max(x_range[0], level.x0 + EDGE), min(x_range[1], level.x0 + size - EDGE)
    y_lo, y_hi = level.y0 + EDGE, level.y0 + size - EDGE
    circles, number = level.rough_circles((x_lo, x_hi), (y_lo, y_hi))
    order = np.argsort(circles[:, 0])
    circles, number, steep = circles[order], number[order], slope_map(level)
    tree = cKDTree(circles[:, :2])
    wanted = np.array([beside in level.shape(k)["name"].lower() for k in range(len(level._kinds))])
    ok = np.flatnonzero(wanted[level.objects["kind"][number]])
    x, y, _ = circles[ok].T
    q = np.arange(-6.0, 6.1, 3.0)                              # the slope around it, over 12 m
    gx, gy = (np.stack([level.height(x + a * dx, y + a * dy) for a in q]).T @ q / (q @ q)
              for dx, dy in ((1, 0), (0, 1)))
    around = np.degrees(np.arctan(np.hypot(gx, gy)))
    ok = ok[(around >= 0.5 * slope[0]) & (around < slope[1])]
    if not len(ok):
        raise SystemExit(f"{level.name}: no object named *{beside}* on such ground")
    routes, middles, tried = [], [], 0
    for length in np.linspace(*LENGTH, count)[::-1]:
        for _ in range(400):
            lines = lines_past(level, rng, steep, circles, tree, ok, length, slope,
                               (x_lo, y_lo, x_hi, y_hi))
            tried += 10000
            found = None
            for line in lines:
                if all(math.dist(line[len(line) // 2], q) > APART for q in middles):
                    found = try_route(level, line, slope)
                if found and sum(beside in n.lower() for n in found["beside"]) >= MIN_BESIDE:
                    break
                found = None
            if found:
                break
        else:
            print(f"  no {length:.0f} m route found")
            continue
        found["mppi_seed"] = int(rng.integers(0, 2 ** 31 - 1))
        routes.append(found); middles.append(line[len(line) // 2])
        print(f"  {len(routes):3d}/{count} after {tried} lines: {length:.0f} m, slope "
              f"{found['slope_deg']:.1f} deg, {len(found['obstacles'])} obstacles, "
              f"{len(found['beside'])} in the lane, needs {found['lane']:.1f} m beside the line",
              flush=True)
    return routes[::-1], tried


def main():
    ap = argparse.ArgumentParser(description="Pick winding routes on a BeamNG level and write them "
                                             "as track files.")
    ap.add_argument("level", help="the level's folder name, e.g. johnson_valley")
    ap.add_argument("--routes", type=int, default=20)
    ap.add_argument("--beside", default="rock", help="routes pass an object of this name")
    ap.add_argument("--slope", type=float, nargs=2, default=(0.0, 10.0), metavar=("FROM", "TO"),
                    help="slope of the ground along the route [deg], 95%% value")
    ap.add_argument("--x", type=float, nargs=2, default=(-1e9, 1e9), metavar=("FROM", "TO"),
                    help="only this part of the level (world x)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--name", required=True, help="the routes are called <name>01, <name>02, ...")
    ap.add_argument("--out", required=True, help="folder for the track files")
    args = ap.parse_args()
    level = Level(args.level)
    routes, tried = pick_routes(level, args.routes, args.beside.lower(), args.slope, args.x, args.seed)
    command = "python " + " ".join(sys.argv).replace("\\", "/")
    for k, r in enumerate(routes, 1):
        name = f"{args.name}{k:02d}"
        about = (f"Winding route on BeamNG's {level.name}, driven as it is (Log/82, Log/90). path: "
                 f"points of it, world [m], the first is the start; radius: of the sharpest bend [m]; "
                 f"slope_deg: of the ground under the car along the path, 95 % value; lane: how far "
                 f"beside the path the car has to go [m]; beside: the obstacles within {LANE} m of it; "
                 f"obstacles [x, y, r]: MPPI frame, from the level's own collision meshes. "
                 f"Written by: {command}")
        write_track(os.path.join(args.out, f"{name}.json"), {"name": name, "about": about, **r})
    print(f"{len(routes)} routes of {tried} lines -> {args.out}")


if __name__ == "__main__":
    main()
