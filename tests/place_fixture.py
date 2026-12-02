"""Synthetic placement boards (board env)."""
import random

import synth


def make(d, n_ic=3, per_ic=7, outline=(0, 0, 50, 40), seed=1, header=True):
    rnd = random.Random(seed)
    parts, nets = [], {}
    k = 0
    # deliberately messy initial placement on a coarse grid (no overlaps)
    slots = [(4 + 4.5 * (i % 10), 4 + 4.0 * (i // 10)) for i in range(80)]
    rnd.shuffle(slots)
    for i in range(n_ic):
        u = f'U{i + 1}'
        x, y = slots.pop()
        parts.append((u, 'Package_SO:SOIC-8_3.9x4.9mm_P1.27mm', x, y, 0, 'F'))
        for j in range(per_ic):
            k += 1
            r = f'R{k}'
            x, y = slots.pop()
            parts.append((r, 'Resistor_SMD:R_0603_1608Metric', x, y, rnd.choice([0, 90]), 'F'))
            nets[f'S{i}_{j}'] = [(u, 1 + j % 8), (r, 1)]
            nets.setdefault(f'L{k}', []).append((r, 2))
    # chain: resistor pad 2 of each IC group goes to the next IC (inter-cluster nets)
    for i in range(n_ic):
        for j in range(2):
            a = f'R{i * per_ic + j + 1}'
            b = f'U{(i + 1) % n_ic + 1}'
            nets[f'L{i * per_ic + j + 1}'] = [(a, 2), (b, 8 - j)]
    nets = {n: p for n, p in nets.items() if len(p) >= 2}
    if header:
        parts.append(('J1', 'Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical', 25, 20, 0, 'F'))
        nets['IO0'] = [('J1', 1), ('U1', 5)]
        nets['IO1'] = [('J1', 2), ('U2', 5)]
    return synth.make_project(d, 'pl', outline, parts, nets)


def make_rules(d, seed=2):
    """Edge connector + a routed (frozen) pair + a bottom-side part that the side rule must flip."""
    parts = [('U1', 'Package_SO:SOIC-8_3.9x4.9mm_P1.27mm', 30, 20, 0, 'F'),
             ('U2', 'Package_SO:SOIC-8_3.9x4.9mm_P1.27mm', 10, 12, 90, 'F'),
             ('R1', 'Resistor_SMD:R_0603_1608Metric', 40, 30, 0, 'F'),
             ('R2', 'Resistor_SMD:R_0603_1608Metric', 20, 30, 0, 'B'),
             ('R3', 'Resistor_SMD:R_0603_1608Metric', 37, 18.095, 0, 'F'),
             ('J1', 'Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical', 25, 15, 90, 'F')]
    nets = {'A': [('U1', 1), ('R1', 1)], 'B': [('U1', 2), ('R2', 1)], 'C': [('U2', 1), ('J1', 1)],
            'D': [('U2', 2), ('J1', 2)], 'E': [('U1', 3), ('U2', 3)], 'F': [('R3', 2), ('U2', 4)],
            'G': [('R1', 2), ('J1', 3)]}
    # U1 pad 8 <-> R3 pad 1 routed (short straight track): both are frozen by routed copper
    pro, pcb = synth.make_project(d, 'pr', (0, 0, 50, 40), parts, dict(nets, H=[('U1', 8), ('R3', 1)]))
    import pcbnew
    b = pcbnew.LoadBoard(pcb)
    pu = [p for p in b.FindFootprintByReference('U1').Pads() if p.GetNumber() == '8'][0]
    pr = [p for p in b.FindFootprintByReference('R3').Pads() if p.GetNumber() == '1'][0]
    t = pcbnew.PCB_TRACK(b); t.SetStart(pu.GetPosition()); t.SetEnd(pr.GetPosition())
    t.SetWidth(pcbnew.FromMM(0.2)); t.SetLayer(pcbnew.F_Cu); t.SetNet(pu.GetNet()); b.Add(t)
    pcbnew.SaveBoard(pcb, b, True)
    synth.write_pro(pro, 'pr')
    return pro, pcb
