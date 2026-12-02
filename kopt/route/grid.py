"""Routing grid + exact rasterised obstacle masks (board env: numpy + shapely).

Cells sit on a lattice x = x0 + i*p, y = y0 + j*p (snapped to the 1 nm board grid). For every routing class k
(distinct track width / clearance / via size among the selected nets) there is

  mask[k][l, y, x]  int32   -1 free, n >= 0 usable only by selected net n (own copper), -2 blocked
  vmask[k][y, x]    int32   same encoding for a through via of class k (all copper layers + holes)

A cell is blocked for a track of class k when the cell centre is closer than
    item.r + w_k/2 + clearance(class k, item net) + delta
to an obstacle item (exact shapely distance to the item's base geometry, see kopt.obstacles). delta is the
per-item sagitta margin sqrt(R^2 + p^2/2) - R, so a straight or 45 deg step between two free cells clears a
convex obstacle. Holes use the board hole clearance, vias additionally hole-to-hole, the outline copper-to-edge,
rule areas their no_tracks / no_vias flags.
"""
import math

import numpy as np
import shapely

from ..geom import snap

FREE, BLOCK = -1, -2


class RouteClass:
    def __init__(self, key, rep_net, width, clearance, via_d, via_drill):
        self.key, self.rep, self.w, self.clr, self.via_d, self.via_drill = key, rep_net, width, clearance, via_d, via_drill

    def __repr__(self):
        return f'RouteClass(w={self.w}, clr={self.clr}, via={self.via_d}/{self.via_drill})'


def route_classes(rules, nets):
    """Group nets by (width, clearance, via). Returns (classes list, {net: class index})."""
    keys, out, of = {}, [], {}
    for n in nets:
        d, dr = rules.via(n)
        k = (round(rules.width(n), 6), round(rules.clearance(n), 6), round(d, 6), round(dr, 6))
        if k not in keys:
            keys[k] = len(out)
            out.append(RouteClass(k, n, k[0], k[1], d, dr))
        of[n] = keys[k]
    return out, of


def default_pitch(classes):
    return min((c.w + c.clr) / 2 for c in classes)


class Grid:
    def __init__(self, model, rules, obstacles, nets, layers, pitch=None, margin_cells=2):
        self.m, self.rules, self.obs = model, rules, obstacles
        self.nets = list(nets)
        self.ni = {n: i for i, n in enumerate(self.nets)}
        self.layers = list(layers)
        self.L = len(self.layers)
        self.classes, self.cls_of = route_classes(rules, self.nets)
        self.p = snap(pitch or default_pitch(self.classes))
        x0, y0, x1, y1 = model['outline_bbox']
        self.x0 = snap(math.floor(x0 / self.p) * self.p)
        self.y0 = snap(math.floor(y0 / self.p) * self.p)
        self.nx = int(math.ceil((x1 - self.x0) / self.p)) + 1
        self.ny = int(math.ceil((y1 - self.y0) / self.p)) + 1
        self.xs = np.array([snap(self.x0 + i * self.p) for i in range(self.nx)])
        self.ys = np.array([snap(self.y0 + j * self.p) for j in range(self.ny)])
        self.mask = [np.full((self.L, self.ny, self.nx), FREE, np.int32) for _ in self.classes]
        self.vmask = [np.full((self.ny, self.nx), FREE, np.int32) for _ in self.classes]
        self._build()

    # ---------------------------------------------------------------- coordinates
    def xy(self, y, x):
        return (float(self.xs[x]), float(self.ys[y]))

    def flat(self, l, y, x):
        return (l * self.ny + y) * self.nx + x

    def unflat(self, f):
        x = f % self.nx
        t = f // self.nx
        return t // self.ny, t % self.ny, x

    def cell_of(self, x, y):
        return int(round((y - self.y0) / self.p)), int(round((x - self.x0) / self.p))

    # ---------------------------------------------------------------- rasterisation
    def _cells_near(self, base, reach):
        bx0, by0, bx1, by1 = base.bounds
        i0 = max(0, int(math.floor((bx0 - reach - self.x0) / self.p)))
        i1 = min(self.nx - 1, int(math.ceil((bx1 + reach - self.x0) / self.p)))
        j0 = max(0, int(math.floor((by0 - reach - self.y0) / self.p)))
        j1 = min(self.ny - 1, int(math.ceil((by1 + reach - self.y0) / self.p)))
        if i0 > i1 or j0 > j1:
            return None
        J, I = np.mgrid[j0:j1 + 1, i0:i1 + 1]
        pts = shapely.points(self.xs[I.ravel()], self.ys[J.ravel()])
        return J.ravel(), I.ravel(), shapely.distance(pts, base)

    def _mark(self, arr, J, I, hit, owner):
        if not hit.any():
            return
        J, I = J[hit], I[hit]
        cur = arr[J, I]
        new = np.where(cur == FREE, owner, np.where(cur == owner, owner, BLOCK))
        arr[J, I] = new

    def _sag(self, R):
        return math.sqrt(R * R + self.p * self.p / 2) - R

    def _build(self):
        rules = self.rules
        li = {l: k for k, l in enumerate(self.layers)}
        all_cu = self.obs.layers
        maxR = max(c.w / 2 + max(c.clr, rules.max_clearance()) for c in self.classes) + 1e-6
        hole_c = rules.hole_clearance
        for it in self.obs.items:
            owner = self.ni.get(it.net, BLOCK) if it.net else BLOCK
            if it.kind == 'hole':
                reach = it.r + max(c.w / 2 for c in self.classes) + max(hole_c, rules.hole_to_hole + max(c.via_drill for c in self.classes)) + max(c.via_d for c in self.classes)
                near = self._cells_near(it.base, reach)
                if near is None:
                    continue
                J, I, d = near
                for k, c in enumerate(self.classes):
                    R = it.r + c.w / 2 + hole_c
                    hit = d < R + self._sag(R)
                    for l in range(self.L):
                        self._mark(self.mask[k][l], J, I, hit, owner)
                    # via of class k: our pad vs their hole (hole clearance), our hole vs their hole (h2h)
                    Rv = max(it.r + c.via_d / 2 + hole_c, it.r + c.via_drill / 2 + rules.hole_to_hole)
                    self._mark(self.vmask[k], J, I, d < Rv + 1e-6, BLOCK)
                continue
            reach = it.r + maxR + max(c.via_d for c in self.classes)
            near = self._cells_near(it.base, reach)
            if near is None:
                continue
            J, I, d = near
            for k, c in enumerate(self.classes):
                clr = rules.clearance(c.rep, it.net or None)
                if it.layer in li:
                    R = it.r + c.w / 2 + clr
                    self._mark(self.mask[k][li[it.layer]], J, I, d < R + self._sag(R), owner)
                if it.layer in all_cu:
                    Rv = max(it.r + c.via_d / 2 + clr, it.r + c.via_drill / 2 + hole_c)
                    self._mark(self.vmask[k], J, I, d < Rv + 1e-6, owner)
        # outline: outside the board or within copper-to-edge
        J, I = np.mgrid[0:self.ny, 0:self.nx]
        J, I = J.ravel(), I.ravel()
        pts = shapely.points(self.xs[I], self.ys[J])
        if self.obs.inside is not None:
            inside = shapely.contains(self.obs.inside, pts)
            de = shapely.distance(pts, self.obs.edge_geom)
        else:
            inside = np.ones(len(J), bool); de = np.full(len(J), 1e9)
        for k, c in enumerate(self.classes):
            bad = ~inside | (de < rules.copper_edge + c.w / 2 + 1e-6)
            for l in range(self.L):
                self.mask[k][l][J[bad], I[bad]] = BLOCK
            badv = ~inside | (de < rules.copper_edge + c.via_d / 2 + 1e-6)
            self.vmask[k][J[badv], I[badv]] = BLOCK
        # rule areas
        for g, ra in self.obs.keepouts:
            near = self._cells_near(g, max(c.via_d for c in self.classes) + self.p)
            if near is None:
                continue
            J, I, d = near
            for k, c in enumerate(self.classes):
                if ra.get('no_tracks'):
                    for l, name in enumerate(self.layers):
                        if name in ra['layers']:
                            h = d < c.w / 2 + self._sag(c.w / 2) + 1e-6
                            self.mask[k][l][J[h], I[h]] = BLOCK
                if ra.get('no_vias') and any(l in ra['layers'] for l in all_cu):
                    self.vmask[k][J[d < c.via_d / 2 + 1e-6], I[d < c.via_d / 2 + 1e-6]] = BLOCK

    # ---------------------------------------------------------------- kernels
    def kernels(self):
        """Exclusion kernels (cell offsets) so that kernel-legal routes keep net-to-net clearance:
        kT track-track, kVT via-track, kVV via-via. Radii from the worst pair of selected classes."""
        r = self.rules
        cs = self.classes
        clr = max(r.clearance(a.rep, b.rep) for a in cs for b in cs)
        w = max(c.w for c in cs)
        d = max(c.via_d for c in cs); dr = max(c.via_drill for c in cs)
        R_tt = (w + clr) / self.p
        R_vt = max(d / 2 + w / 2 + clr, dr / 2 + w / 2 + r.hole_clearance) / self.p
        R_vv = max(d + clr, dr + r.hole_to_hole, d / 2 + dr / 2 + r.hole_clearance) / self.p
        return kernel(R_tt), kernel(R_vt), kernel(R_vv)

    # ---------------------------------------------------------------- terminals
    def copper_cells(self, item, l):
        """Flat cell indices on routing layer index l whose centre lies inside the item's copper."""
        near = self._cells_near(item.base, item.r + self.p)
        if near is None:
            return []
        J, I, d = near
        hit = d <= max(item.r - 1e-6, 0.0) if item.r > 0 else d <= 1e-9
        return [self.flat(l, int(j), int(i)) for j, i in zip(J[hit], I[hit])]


def kernel(R):
    n = int(math.ceil(R))
    out = [(dy, dx) for dy in range(-n, n + 1) for dx in range(-n, n + 1) if dy * dy + dx * dx < R * R - 1e-9]
    return np.array(out, dtype=np.int64).reshape(-1, 2)
