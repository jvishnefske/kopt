"""kopt.model.extract: Margin-layer graphics become `edge_items` (board edges for KiCad's copper_edge_clearance).

KiCad 10 DRC, measured with kicad-cli on a board like the one built here: Margin shapes (board-level and footprint
graphics) are edges with their stroke width and fill; texts on Margin are not."""
import pytest

from conftest import needs_board


def _bbox(o):
    xs = [p[0] for p in o['outer']]
    ys = [p[1] for p in o['outer']]
    return min(xs), min(ys), max(xs), max(ys)


def _board(tmp_path, margin=True):
    import pcbnew
    F = pcbnew.FromMM
    b = pcbnew.BOARD()
    net = pcbnew.NETINFO_ITEM(b, 'N1')
    b.Add(net)

    def shape(layer, a, c, w, parent=None, kind=None, filled=False):
        s = pcbnew.PCB_SHAPE(parent or b)
        s.SetShape(kind if kind is not None else pcbnew.SHAPE_T_SEGMENT)
        s.SetLayer(layer)
        s.SetStart(pcbnew.VECTOR2I(F(a[0]), F(a[1])))
        s.SetEnd(pcbnew.VECTOR2I(F(c[0]), F(c[1])))
        s.SetWidth(F(w))
        s.SetFilled(filled)
        (parent or b).Add(s)

    for a, c in [((0, 0), (60, 0)), ((60, 0), (60, 40)), ((60, 40), (0, 40)), ((0, 40), (0, 0))]:
        shape(pcbnew.Edge_Cuts, a, c, 0.05)
    if margin:
        M = pcbnew.Margin
        shape(M, (2, 15), (58, 15), 0.254)                                         # a drafting line
        fp = pcbnew.FOOTPRINT(b)
        fp.SetReference('X1')
        b.Add(fp)
        shape(M, (25, 25), (35, 25), 0.2, parent=fp)                               # footprint graphic
        shape(M, (5, 28), (15, 36), 0.0, kind=pcbnew.SHAPE_T_RECT, filled=True)    # filled: solid
        shape(M, (40, 28), (55, 36), 0.1, kind=pcbnew.SHAPE_T_RECT)                # unfilled: a ring
        t = pcbnew.PCB_TEXT(b)                                                     # text: not an edge
        t.SetText('TEXT')
        t.SetLayer(M)
        t.SetPosition(pcbnew.VECTOR2I(F(20), F(8)))
        b.Add(t)
    p = str(tmp_path / 'm.kicad_pcb')
    pcbnew.SaveBoard(p, b)
    return p


@needs_board
def test_margin_graphics_are_edge_items(tmp_path):
    from kopt import model as M
    m = M.extract(_board(tmp_path))
    assert m['kopt_model'] == 2
    items = m['edge_items']
    assert len(items) == 4 and m['features']['margin_polys'] == 4
    boxes = {tuple(round(v, 2) for v in _bbox(o)): o for o in items}
    # the line with its stroke (0.127 half width, round caps)
    assert (1.87, 14.87, 58.13, 15.13) in boxes
    # the footprint graphic
    assert (24.9, 24.9, 35.1, 25.1) in boxes
    # filled rectangle: one solid polygon, no hole
    solid = [o for b, o in boxes.items() if b[0] == 5.0 and b[2] == 15.0]
    assert len(solid) == 1 and solid[0]['holes'] == []
    # unfilled rectangle: its stroke ring, the inside is a hole (free)
    ring = [o for b, o in boxes.items() if b[0] == 39.95]
    assert len(ring) == 1 and len(ring[0]['holes']) == 1
    # nothing near the text
    assert not any(b[1] < 10 for b in boxes)


@needs_board
def test_no_margin_no_key(tmp_path):
    from kopt import model as M
    m = M.extract(_board(tmp_path, margin=False))
    assert 'edge_items' not in m and 'margin_polys' not in m['features']
