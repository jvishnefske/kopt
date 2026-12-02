"""Per-net routed/unrouted connections from KiCad's own connectivity (board env).

unrouted(net) = (connected components among the net's pads) - 1, with zones filled. This counts the
same thing as the DRC 'unconnected items' list (one entry per missing ratsnest edge)."""
import collections

import pcbnew


def pad_components(board, nets=None, fill=False):
    if board is None:
        raise ValueError('board is None (pcbnew.LoadBoard failed; is the path a .kicad_pcb?)')
    if fill:
        pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    board.BuildConnectivity()
    c = board.GetConnectivity()
    bynet = collections.defaultdict(list)
    for f in board.GetFootprints():
        for p in f.Pads():
            n = p.GetNetname()
            if not n or p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
                continue
            if nets is not None and n not in nets:
                continue
            bynet[n].append(p)
    out = {}
    for n, pads in bynet.items():
        if len(pads) < 2:
            continue
        idx = {p.m_Uuid.AsString(): i for i, p in enumerate(pads)}
        parent = list(range(len(pads)))
        def find(i):
            while parent[i] != i:
                parent[i] = parent[parent[i]]; i = parent[i]
            return i
        for i, p in enumerate(pads):
            for q in c.GetConnectedItems(p):          # transitive cluster (tracks, vias, zones, pads)
                if q.GetClass() != 'PAD':
                    continue
                j = idx.get(q.m_Uuid.AsString())
                if j is not None:
                    a, b = find(i), find(j)
                    if a != b:
                        parent[a] = b
        comps = collections.defaultdict(list)
        for i, p in enumerate(pads):
            comps[find(i)].append(f'{p.GetParentFootprint().GetReference()}.{p.GetNumber()}')
        out[n] = list(comps.values())
    return out


def unrouted(board, nets=None, fill=False):
    comps = pad_components(board, nets, fill)
    per = {n: len(c) - 1 for n, c in comps.items() if len(c) > 1}
    return sum(per.values()), per
