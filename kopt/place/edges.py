"""Edge-connector inputs for placement (board env): which parts are edge parts and how they mate.
Thin wrapper over kopt.edges (table in kopt.toml [edge_footprints], --edge REF:N|S|E|W|auto).

The flush tolerance is tightened per part so its copper pads keep the board copper-to-edge clearance: with the
front face at offset `face` along the mating direction u and the farthest pad copper at `pad_ext` (q . u),
overhang <= face - pad_ext - copper_edge (lesson: a flush connector put its mounting pads inside the edge clearance)."""
import pcbnew

from .. import edges as E

MM = pcbnew.ToMM


def pad_extreme(f, u):
    """Max over the footprint's copper pad polygons of (point - origin) . u (world orientation)."""
    ox, oy = MM(f.GetPosition().x), MM(f.GetPosition().y)
    best = None
    for p in f.Pads():
        if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
            continue
        for l in (pcbnew.F_Cu, pcbnew.B_Cu):
            if not p.IsOnLayer(l):
                continue
            ps = p.GetEffectivePolygon(l, pcbnew.ERROR_OUTSIDE)
            for i in range(ps.OutlineCount()):
                o = ps.Outline(i)
                for k in range(o.PointCount()):
                    q = o.CPoint(k)
                    d = (MM(q.x) - ox) * u[0] + (MM(q.y) - oy) * u[1]
                    best = d if best is None else max(best, d)
    return best


def edge_rows(board, cfg, edge_args, log=None):
    rows = E.survey(board, cfg, E.parse_edge_args(edge_args))
    exp = E.parse_edge_args(edge_args)
    ce = MM(board.GetDesignSettings().m_CopperEdgeClearance)
    for r, x in rows.items():
        want = exp.get(r)
        if want and want != 'auto':
            x['edge'] = want
        f = board.FindFootprintByReference(r)
        ext = pad_extreme(f, x['mate_world'])
        if ext is None:
            continue
        lo, hi = x['tol']
        cap = x['face_offset'] - ext - ce
        if cap < hi:
            x['tol'] = (lo, cap) if cap >= lo else (lo, lo)
            x['pad_cap'] = round(cap, 4)
            if cap < lo and log:
                log('warn', msg=f'{r}: pads need overhang <= {cap:.3f} mm, below the flush tolerance {lo} mm; '
                                f'placed at the tolerance limit (copper-to-edge will fail)')
    return rows
