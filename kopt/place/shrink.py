"""Shrink helpers (board env): target parsing, frozen containment, frozen edge parts pinning outline edges.

Lexicographic, one shared budget (cpsat_place.solve_one): phase 1 min HPWL inside the target (or the current
outline for --outline auto), phase 2 min (W + H) under HPWL <= (1 + wl_slack) * phase-1 HPWL.
"""
import math
import re


def parse_outline(spec, frame):
    """'auto' -> None; 'WxH' (mm) -> [W, H] grid units."""
    if not spec or spec == 'auto':
        return None
    m = re.fullmatch(r'\s*([0-9.]+)\s*[xX]\s*([0-9.]+)\s*', spec)
    if not m:
        raise SystemExit(f'--outline: expected WxH in mm or auto, got {spec!r}')
    return [float(m.group(1)) / frame['g'], float(m.group(2)) / frame['g']]


def parse_slack(s):
    s = str(s).strip()
    return float(s[:-1]) / 100.0 if s.endswith('%') else float(s)


def spec(parts, state, frame, margin, outline, aspect=None, slack='5%'):
    O, g = frame['O'], frame['g']
    fx0 = fy0 = math.inf; fx1 = fy1 = -math.inf
    fixed_edges = []
    for r, p in parts.items():
        if p.movable:
            continue
        x, y, d = state[r]
        if p.edge:
            from ..edges import rot
            E = p.edge
            dw = rot(tuple(E['mate_world']), d)
            fx, fy = x + E['face_offset'] * dw[0], y + E['face_offset'] * dw[1]
            side = E['edge']
            face = (fy - O[1]) / g if side in 'NS' else (fx - O[0]) / g
            fixed_edges.append({'side': side, 'face': face, 'lo': (E['tol'][0] + 0.03) / g, 'hi': (E['tol'][1] - 0.03) / g})
            # the other axis still has to be inside
            b = p.bbox_at(x, y, d)
            if side in 'NS':
                fx0, fx1 = min(fx0, b[0] - margin), max(fx1, b[2] + margin)
            else:
                fy0, fy1 = min(fy0, b[1] - margin), max(fy1, b[3] + margin)
            continue
        b = p.bbox_at(x, y, d)
        fx0, fy0 = min(fx0, b[0] - margin), min(fy0, b[1] - margin)
        fx1, fy1 = max(fx1, b[2] + margin), max(fy1, b[3] + margin)
    inside = None
    if fx0 < math.inf or fy0 < math.inf:
        inside = [(fx0 - O[0]) / g if fx0 < math.inf else frame['x1'], (fy0 - O[1]) / g if fy0 < math.inf else frame['y1'],
                  (fx1 - O[0]) / g if fx1 > -math.inf else 0, (fy1 - O[1]) / g if fy1 > -math.inf else 0]
    return {'target': parse_outline(outline, frame), 'aspect': aspect, 'aspect_tol': 0.05,
            'slack': parse_slack(slack), 'inside': inside, 'fixed_edges': fixed_edges}


def rect_mm(edges, frame):
    O, g = frame['O'], frame['g']
    return (round(O[0] + edges['W'] * g, 6), round(O[1] + edges['N'] * g, 6),
            round(O[0] + edges['E'] * g, 6), round(O[1] + edges['S'] * g, 6))
