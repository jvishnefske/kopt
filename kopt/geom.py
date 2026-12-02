"""Pure-python geometry helpers (no shapely, no pcbnew): usable in both envs.

Coordinates are mm floats. KiCad's internal unit is 1 nm, so every coordinate handed to the board or to a
lattice is snapped with `snap()` first: obstacle coordinates and solver slot coordinates then agree exactly
(lesson: float noise lost exact-fit slots).
"""
import math

IU_PER_MM = 1_000_000
EPS = 1e-9


def snap(v):
    """Snap a mm value to the 1 nm board grid."""
    return round(v * IU_PER_MM) / IU_PER_MM


def snap_pt(p):
    return (snap(p[0]), snap(p[1]))


def to_iu(v):
    return int(round(v * IU_PER_MM))


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def pseg(p, a, b):
    """Distance from point p to segment ab."""
    ax, ay = a; bx, by = b; px, py = p
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    if L2 < EPS * EPS:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _orient(a, b, c):
    v = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    return 0 if abs(v) < 1e-15 else (1 if v > 0 else -1)


def segs_cross(a, b, c, d):
    o1, o2, o3, o4 = _orient(a, b, c), _orient(a, b, d), _orient(c, d, a), _orient(c, d, b)
    if o1 != o2 and o3 != o4:
        return True
    def on(p, q, r):
        return min(p[0], r[0]) - EPS <= q[0] <= max(p[0], r[0]) + EPS and min(p[1], r[1]) - EPS <= q[1] <= max(p[1], r[1]) + EPS
    return (o1 == 0 and on(a, c, b)) or (o2 == 0 and on(a, d, b)) or (o3 == 0 and on(c, a, d)) or (o4 == 0 and on(c, b, d))


def segseg(a, b, c, d):
    """Distance between segments ab and cd."""
    if segs_cross(a, b, c, d):
        return 0.0
    return min(pseg(a, c, d), pseg(b, c, d), pseg(c, a, b), pseg(d, a, b))


def rectseg(rect, a, b):
    """Distance from axis-aligned rect (x0,y0,x1,y1) to segment ab (0 if they touch/overlap)."""
    x0, y0, x1, y1 = rect
    if x0 <= a[0] <= x1 and y0 <= a[1] <= y1:
        return 0.0
    c = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    return min(segseg(a, b, c[i], c[(i + 1) % 4]) for i in range(4))


def polyline_length(pts):
    return sum(dist(p, q) for p, q in zip(pts, pts[1:]))


def direction(a, b, tol=1e-9):
    """Unit direction snapped to the 8 compass directions when within tol, else the exact unit vector."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    L = math.hypot(dx, dy)
    if L < tol:
        return None
    return (round(dx / L, 6), round(dy / L, 6))


def merge_collinear(pts, tol=1e-6):
    """Drop repeated points and interior points of straight same-direction runs."""
    out = [pts[0]]
    for p in pts[1:]:
        if dist(p, out[-1]) < tol:
            continue
        if len(out) >= 2:
            (ax, ay), (bx, by) = out[-2], out[-1]
            cross = (bx - ax) * (p[1] - ay) - (by - ay) * (p[0] - ax)
            dot = (bx - ax) * (p[0] - bx) + (by - ay) * (p[1] - by)
            if abs(cross) < tol and dot > 0:
                out[-1] = p
                continue
        out.append(p)
    return out


def bends(pts):
    """Direction changes along a polyline."""
    dirs = [direction(a, b) for a, b in zip(pts, pts[1:])]
    dirs = [d for d in dirs if d is not None]
    return sum(1 for a, b in zip(dirs, dirs[1:]) if a != b)


def path45(a, b, diag_first=True):
    """Shortest 0/45/90 deg path a->b: one diagonal and one orthogonal leg (returns the points)."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    m = min(abs(dx), abs(dy))
    sx, sy = math.copysign(1, dx), math.copysign(1, dy)
    if m < EPS or abs(abs(dx) - abs(dy)) < EPS:
        return [a, b]
    if diag_first:
        mid = (a[0] + sx * m, a[1] + sy * m)
    else:
        mid = (b[0] - sx * m, b[1] - sy * m)
    return [a, snap_pt(mid), b]


def offset_polyline(pts, d):
    """Offset a polyline by d (left of travel positive) with mitred joints (exact for 0/45/90 deg corners)."""
    if len(pts) < 2:
        return list(pts)
    norms = []
    for a, b in zip(pts, pts[1:]):
        L = dist(a, b)
        norms.append((-(b[1] - a[1]) / L, (b[0] - a[0]) / L))
    out = [(pts[0][0] + d * norms[0][0], pts[0][1] + d * norms[0][1])]
    for i in range(1, len(pts) - 1):
        n1, n2 = norms[i - 1], norms[i]
        bx, by = n1[0] + n2[0], n1[1] + n2[1]
        bl = math.hypot(bx, by)
        if bl < 1e-9:
            out.append((pts[i][0] + d * n1[0], pts[i][1] + d * n1[1]))
            continue
        bx, by = bx / bl, by / bl
        cos_half = bx * n1[0] + by * n1[1]
        k = d / cos_half
        out.append((pts[i][0] + k * bx, pts[i][1] + k * by))
    out.append((pts[-1][0] + d * norms[-1][0], pts[-1][1] + d * norms[-1][1]))
    return out


def poly_area(poly):
    s = 0.0
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        s += x1 * y2 - x2 * y1
    return abs(s) / 2


def bbox_of(points):
    xs = [p[0] for p in points]; ys = [p[1] for p in points]
    return (min(xs), min(ys), max(xs), max(ys))


def rot_pt(p, deg, origin=(0.0, 0.0)):
    """Rotate like KiCad: positive degrees are counter-clockwise on screen (y down)."""
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    x, y = p[0] - origin[0], p[1] - origin[1]
    return (origin[0] + x * c + y * s, origin[1] - x * s + y * c)
