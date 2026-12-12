"""kopt.model.extract: the Edge.Cuts graphics as drawn become `edge_shapes` (the Rust perimeter detector,
rust/src/placement/perimeter.rs, chains them itself so that it can bridge gaps and name open ends)."""
from conftest import needs_board


def _board(tmp_path, edge=True):
    import pcbnew
    F = pcbnew.FromMM
    b = pcbnew.BOARD()
    V = lambda p: pcbnew.VECTOR2I(F(p[0]), F(p[1]))  # noqa: E731

    def shape(kind, layer=pcbnew.Edge_Cuts, parent=None):
        s = pcbnew.PCB_SHAPE(parent or b)
        s.SetShape(kind)
        s.SetLayer(layer)
        s.SetWidth(F(0.05))
        return s

    def line(a, c, layer=pcbnew.Edge_Cuts, parent=None):
        s = shape(pcbnew.SHAPE_T_SEGMENT, layer, parent)
        s.SetStart(V(a))
        s.SetEnd(V(c))
        (parent or b).Add(s)

    # a drafting line on another layer is never an edge shape
    line((1, 1), (9, 1), layer=pcbnew.Dwgs_User)
    if edge:
        # three sides as lines, drawn in no particular order or direction; the fourth is a footprint graphic
        line((60, 0), (0, 0))
        line((60, 40), (60, 0))
        line((0, 40), (60, 40))
        fp = pcbnew.FOOTPRINT(b)
        fp.SetReference('J1')
        b.Add(fp)
        line((0, 0), (0, 40), parent=fp)
        # a rectangular cutout, a round hole, an arc and a polygon
        r = shape(pcbnew.SHAPE_T_RECT)
        r.SetStart(V((10, 10)))
        r.SetEnd(V((20, 15)))
        b.Add(r)
        c = shape(pcbnew.SHAPE_T_CIRCLE)
        c.SetCenter(V((40, 20)))
        c.SetEnd(V((43, 20)))
        b.Add(c)
        a = shape(pcbnew.SHAPE_T_ARC)
        a.SetArcGeometry(V((30, 30)), V((32, 32)), V((34, 30)))
        b.Add(a)
        p = shape(pcbnew.SHAPE_T_POLY)
        p.SetPolyPoints([V((50, 30)), V((55, 30)), V((55, 35))])
        b.Add(p)
    path = str(tmp_path / 'e.kicad_pcb')
    pcbnew.SaveBoard(path, b)
    return path


@needs_board
def test_edge_cuts_graphics_are_edge_shapes(tmp_path):
    from kopt import model as M
    m = M.extract(_board(tmp_path))
    shapes = m['edge_shapes']
    kinds = sorted(s['type'] for s in shapes)
    assert kinds == ['arc', 'circle', 'line', 'line', 'line', 'line', 'poly', 'rect']
    lines = [s for s in shapes if s['type'] == 'line']
    assert all(len(s['pts']) == 2 for s in lines)
    # the footprint's graphic carries its reference, board graphics none
    assert [s.get('ref') for s in lines].count('J1') == 1
    assert [s['pts'] for s in lines if s.get('ref') == 'J1'] == [[[0.0, 0.0], [0.0, 40.0]]]
    rect = next(s for s in shapes if s['type'] == 'rect')
    assert sorted(map(tuple, rect['pts'])) == [(10.0, 10.0), (10.0, 15.0), (20.0, 10.0), (20.0, 15.0)]
    circle = next(s for s in shapes if s['type'] == 'circle')
    assert circle['pts'] == [[40.0, 20.0]] and abs(circle['r'] - 3.0) < 1e-6
    arc = next(s for s in shapes if s['type'] == 'arc')
    # start, mid, end (KiCad may store the arc in the other direction)
    assert sorted([arc['pts'][0], arc['pts'][2]]) == [[30.0, 30.0], [34.0, 30.0]]
    assert abs(arc['pts'][1][0] - 32.0) < 1e-3 and abs(arc['pts'][1][1] - 32.0) < 1e-3
    poly = next(s for s in shapes if s['type'] == 'poly')
    assert sorted(map(tuple, poly['pts'])) == [(50.0, 30.0), (55.0, 30.0), (55.0, 35.0)]
    # nothing from the drafting layer
    assert not any(s['pts'][0] == [1.0, 1.0] for s in shapes)


@needs_board
def test_no_edge_cuts_no_key(tmp_path):
    from kopt import model as M
    m = M.extract(_board(tmp_path, edge=False))
    assert 'edge_shapes' not in m
