"""Exact acceptance checks, legaliser and greedy swap/shift moves (board env: shapely + numpy).

Lesson 2: abstract solutions that don't realize are worthless, so every candidate state is checked with the
real courtyard polygons (same side; THT parts on both) and the real outline before it is offered.
"""
import collections
import math
import random

import numpy as np
import shapely
from shapely import STRtree

from .prep import outline_geom, SIDE_N

# KiCad flags any positive-area courtyard overlap, even a 1 nm sliver (a 1 nm x 0.9 mm strip is 9e-7 mm^2)
AREA_EPS = 1e-12


def _poly(pts):
    G = shapely.Polygon(pts)
    return G if G.is_valid else G.buffer(0)


class Checker:
    def __init__(self, model, parts, margin=0.0, outline_rect=None, copper=None):
        self.parts = parts
        self.copper = {s: (STRtree(g) if g else None, g) for s, g in (copper or {}).items()}
        board = shapely.box(*outline_rect) if outline_rect else outline_geom(model)
        self.inner = board.buffer(-margin, join_style='mitre') if margin > 0 else board
        self.board = board

    def geoms(self, state, refs=None):
        out = {}
        for r in (refs if refs is not None else state):
            x, y, d = state[r]
            gs = [_poly(p) for p in self.parts[r].geom(x, y, d)]
            out[r] = shapely.union_all(gs) if len(gs) > 1 else gs[0]
        return out

    def _conflict(self, a, b):
        pa, pb = self.parts[a], self.parts[b]
        return pa.side == pb.side or pa.tht or pb.tht

    def overlap_pairs(self, state, G=None):
        G = G or self.geoms(state)
        refs = list(G)
        geo = [G[r] for r in refs]
        tree = STRtree(geo)
        ia, ib = tree.query(geo, predicate='intersects')
        pairs = set()
        for i, j in zip(ia, ib):
            if i >= j:
                continue
            a, b = refs[i], refs[j]
            if self._conflict(a, b) and geo[i].intersection(geo[j]).area > AREA_EPS:
                pairs.add((a, b) if a < b else (b, a))
        return pairs

    def hits_copper(self, ref, g):
        p = self.parts[ref]
        for s in (('F', 'B') if p.tht else (p.side,)):
            tree, gs = self.copper.get(s, (None, []))
            if tree is not None and len(tree.query(g, predicate='intersects')):
                return True
        return False

    def inside(self, ref, g):
        p = self.parts[ref]
        if p.edge:
            return True
        return self.inner.buffer(1e-6).contains(g)


class Index:
    """Incremental exact overlap index for local moves."""

    def __init__(self, checker, state):
        self.c = checker
        self.state = dict(state)
        self.G = checker.geoms(state)
        self._rebuild()

    def _rebuild(self):
        self.refs = list(self.G)
        self.tree = STRtree([self.G[r] for r in self.refs])

    def legal(self, ref, pose, ignore=()):
        g = shapely.union_all([_poly(p) for p in self.c.parts[ref].geom(*pose)])
        if not self.c.inside(ref, g) or self.c.hits_copper(ref, g):
            return False, g
        for i in self.tree.query(g, predicate='intersects'):
            o = self.refs[i]
            if o == ref or o in ignore:
                continue
            if self.c._conflict(ref, o) and self.G[o].intersection(g).area > AREA_EPS:
                return False, g
        return True, g

    def set(self, ref, pose, g):
        self.state[ref] = pose
        self.G[ref] = g
        self._dirty = True


class Wirelength:
    """Incremental HPWL over the same nets kopt.metrics.hpwl uses (all nets with >= 2 pads)."""

    def __init__(self, parts, state):
        self.parts = parts
        self.by_net = collections.defaultdict(list)
        self.ref_nets = collections.defaultdict(set)
        for r, p in parts.items():
            for k, (net, dx, dy) in enumerate(p.pads):
                if net:
                    self.by_net[net].append((r, k))
                    self.ref_nets[r].add(net)
        self.by_net = {n: v for n, v in self.by_net.items() if len(v) >= 2}
        self.state = dict(state)
        self.pp = {r: parts[r].pad_pos(*state[r]) for r in parts}
        self.net_hp = {n: self._net(n) for n in self.by_net}

    def _net(self, n, override=None):
        xs, ys = [], []
        for r, k in self.by_net[n]:
            pp = override[r] if override and r in override else self.pp[r]
            xs.append(pp[k][1]); ys.append(pp[k][2])
        return (max(xs) - min(xs)) + (max(ys) - min(ys))

    def total(self):
        return sum(self.net_hp.values())

    def delta(self, poses):
        """HPWL change if refs move to poses {ref: (x, y, d)}."""
        ov = {r: self.parts[r].pad_pos(*p) for r, p in poses.items()}
        nets = set().union(*[self.ref_nets[r] for r in poses]) & set(self.by_net)
        return sum(self._net(n, ov) - self.net_hp[n] for n in nets), ov, nets

    def apply(self, poses, ov, nets):
        for r, p in poses.items():
            self.state[r] = p; self.pp[r] = ov[r]
        for n in nets:
            self.net_hp[n] = self._net(n)


def legalize(checker, state, movable, grid=0.25, radius_mm=15.0, log=None):
    """Move movable parts out of exact overlaps / out-of-outline to the nearest legal spot (spiral search)."""
    idx = Index(checker, state)
    bad = set()
    for a, b in checker.overlap_pairs(state, idx.G):
        for r in (a, b):
            if r in movable:
                bad.add(r); break
    for r in movable:
        if not checker.inside(r, idx.G[r]) or checker.hits_copper(r, idx.G[r]):
            bad.add(r)
    fixed = 0
    for r in sorted(bad, key=lambda r: -idx.G[r].area):
        x, y, d = idx.state[r]
        ok, g = idx.legal(r, (x, y, d))
        if ok:
            continue
        done = False
        steps = int(radius_mm / grid)
        for ring in range(1, steps):
            for i in range(-ring, ring + 1):
                for j in (-ring, ring) if abs(i) != ring else range(-ring, ring + 1):
                    pose = (round(x + i * grid, 6), round(y + j * grid, 6), d)
                    ok, g = idx.legal(r, pose)
                    if ok:
                        idx.set(r, pose, g); idx._rebuild(); done = True; fixed += 1
                        break
                if done:
                    break
            if done:
                break
    return idx.state, fixed, len(bad)


def greedy_moves(checker, state, movable, wl, grid=0.25, max_step=8, swaps=True, budget_s=10.0, rng=None,
                 edge_refs=()):
    """Shift each movable part toward lower HPWL (exact-legal steps) and swap same-footprint pairs."""
    import time
    t0 = time.time()
    rng = rng or random.Random(0)
    idx = Index(checker, state)
    gain = 0.0
    mv = [r for r in movable if r not in edge_refs]
    rng.shuffle(mv)
    for r in mv:
        if time.time() - t0 > budget_s:
            break
        x, y, d = idx.state[r]
        best = None
        for s in (1, 2, 4, max_step):
            for dx, dy in ((s, 0), (-s, 0), (0, s), (0, -s)):
                pose = (round(x + dx * grid, 6), round(y + dy * grid, 6), d)
                dh, ov, nets = wl.delta({r: pose})
                if dh < -1e-9 and (best is None or dh < best[0]):
                    ok, g = idx.legal(r, pose)
                    if ok:
                        best = (dh, pose, g, ov, nets)
        if best:
            dh, pose, g, ov, nets = best
            idx.set(r, pose, g); idx._rebuild(); wl.apply({r: pose}, ov, nets); gain += dh
    if swaps:
        bylib = collections.defaultdict(list)
        for r in mv:
            bylib[(checker.parts[r].lib_id, checker.parts[r].side)].append(r)
        for lib, rs in bylib.items():
            if len(rs) < 2:
                continue
            for i in range(len(rs)):
                if time.time() - t0 > budget_s:
                    break
                for j in range(i + 1, len(rs)):
                    a, b = rs[i], rs[j]
                    pa, pb = idx.state[a], idx.state[b]
                    poses = {a: pb, b: pa}
                    dh, ov, nets = wl.delta(poses)
                    if dh >= -1e-9:
                        continue
                    ok1, g1 = idx.legal(a, pb, ignore=(b,))
                    ok2, g2 = idx.legal(b, pa, ignore=(a,))
                    if ok1 and ok2 and g1.intersection(g2).area <= 1e-6:
                        idx.set(a, pb, g1); idx.set(b, pa, g2); idx._rebuild(); wl.apply(poses, ov, nets); gain += dh
    return idx.state, gain
