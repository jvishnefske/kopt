"""Count vias whose centre lies in an SMD pad of the same net (via in pad), split U1/U2 vs other parts.
Usage: bin/kpy-rs scripts/via_in_pad.py BOARD.kicad_pcb (the file name must end in .kicad_pcb)."""
import sys, pcbnew, collections
b = pcbnew.LoadBoard(sys.argv[1])
pads = [(p, fp.GetReference()) for fp in b.GetFootprints() for p in fp.Pads()]
c = collections.Counter(); refs = collections.Counter(); sizes=collections.Counter()
for t in b.GetTracks():
    if t.GetClass() != 'PCB_VIA': continue
    pos = t.GetPosition()
    for p, ref in pads:
        if p.GetNetCode() == t.GetNetCode() and p.HitTest(pos) and p.GetAttribute() == pcbnew.PAD_ATTRIB_SMD:
            fpside = 'B' if p.GetParentFootprint().GetLayer() == pcbnew.B_Cu else 'F'
            key = 'U1/U2' if ref in ('U1','U2') else 'other'
            c[key] += 1
            if key == 'other': refs[ref] += 1; sizes[f'{pcbnew.ToMM(t.GetWidth(pcbnew.F_Cu)):.3f}/{pcbnew.ToMM(t.GetDrillValue()):.3f}'] += 1
            break
print(dict(c)); print(len(refs), sorted(refs.items())); print(dict(sizes))
