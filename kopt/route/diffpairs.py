"""Differential pair detection from net names (_P/_N, +/-, P/N suffix) or explicit config pairs. Pure python."""
import re

_PAT = [(re.compile(r'^(.*?)(_P|_N)$'), {'_P': 'P', '_N': 'N'}),
        (re.compile(r'^(.*?)([+-])$'), {'+': 'P', '-': 'N'}),
        (re.compile(r'^(.*?)(P|N)$'), {'P': 'P', 'N': 'N'})]


def detect(nets, explicit=None):
    """[(p_net, n_net)] pairs. Explicit pairs (config) win; then suffix rules on the short name."""
    out = [tuple(p) for p in (explicit or [])]
    used = {n for p in out for n in p}
    names = set(nets)
    for rxp, pol in _PAT:
        for n in sorted(names):
            if n in used:
                continue
            m = rxp.match(n)
            if not m or pol.get(m.group(2)) != 'P':
                continue
            base = m.group(1)
            neg = [k for k, v in pol.items() if v == 'N'][0]
            other = base + neg
            if other in names and other not in used and base:
                out.append((n, other)); used |= {n, other}
    return out
