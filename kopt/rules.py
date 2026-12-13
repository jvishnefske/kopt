"""Rule resolution from the project: net classes + board setup minimums + .kicad_dru + config regions.

Pure python (works on the BoardModel dict) so both the board and the solver env can use it.

KiCad 10 precedence (verified with kicad-cli 10.0.8): when a project file assigns net classes, the net-class
clearance / track width win over custom (rule ... (constraint clearance ...)) rules. Disallow rules (via types)
still apply. `rules.dru_clearance = "max"` in kopt.toml switches to max(netclass, custom).
"""
import math
import re
from . import sexpr
from .config import rx, net_match

VIA_TYPES = ('through', 'blind', 'buried', 'micro')


def parse_dru(text):
    """Parse a .kicad_dru into [{name, condition, constraints:[{kind, min, opt, max, args}], layer}]."""
    if not text:
        return []
    try:
        tree = sexpr.parse(sexpr.strip_comments(text))
    except ValueError:
        return []  # a malformed rules file has no rules (as the Rust reader)
    rules = []
    for r in sexpr.find_all(tree, 'rule'):
        cond = sexpr.find(r, 'condition')
        lay = sexpr.find(r, 'layer')
        cons = []
        for c in sexpr.find_all(r, 'constraint'):
            d = {'kind': _arg(c, 1, ''), 'args': [x for x in c[2:] if not isinstance(x, list)]}
            for sub in c[2:]:
                if isinstance(sub, list) and sub and sub[0] in ('min', 'opt', 'max'):
                    d[sub[0]] = _mm(_arg(sub, 1, None))
            cons.append(d)
        rules.append({'name': _arg(r, 1, ''), 'condition': _arg(cond, 1, '') if cond else '', 'constraints': cons,
                      'layer': _arg(lay, 1, None) if lay else None})
    return rules


def _arg(node, i, default):
    """The i-th item of a list node, or default when the node is too short."""
    return node[i] if len(node) > i else default


def _mm(v):
    v = str(v)
    m = re.fullmatch(r'([-0-9.eE+]+)\s*(mm|mil|in|um)?', v)
    if not m:
        return None
    try:
        x = float(m.group(1))
    except ValueError:  # e.g. '-' or 'e': the character class admits non-numbers
        return None
    return {'mm': x, None: x, 'mil': x * 0.0254, 'in': x * 25.4, 'um': x / 1000}[m.group(2)]


def via_restrictions(dru_rules):
    """Allowed via types from disallow rules. Recognises `disallow via` gated by Via_Type conditions and
    direct `disallow blind_via|micro_via|buried_via|through_via`."""
    allowed = set(VIA_TYPES)
    for r in dru_rules:
        for c in r['constraints']:
            if c['kind'] != 'disallow':
                continue
            for a in c['args']:
                if a in ('blind_via', 'micro_via', 'buried_via', 'through_via'):
                    allowed.discard(a.split('_')[0])
                elif a == 'via':
                    cond = r['condition'].replace('"', "'")
                    m = re.search(r"A\.Via_Type\s*(==|!=)\s*'(\w+)'", cond)
                    if not cond.strip():
                        allowed.clear()
                    elif m:
                        t = m.group(2).lower()
                        t = {'micro': 'micro', 'blind/buried': 'blind', 'through': 'through'}.get(t, t)
                        if m.group(1) == '!=':
                            allowed &= {t}
                        else:
                            allowed.discard(t)
                            if t == 'blind':
                                allowed.discard('buried')
    return sorted(allowed)


def custom_clearances(dru_rules):
    """[(rule name, condition, min clearance)] for reporting / dru_clearance=max."""
    out = []
    for r in dru_rules:
        for c in r['constraints']:
            if c['kind'] == 'clearance' and c.get('min') is not None:
                out.append((r['name'], r['condition'], c['min']))
    return out


class Rules:
    """Effective rules for a board model (dict from kopt.model) + config."""

    def __init__(self, model, cfg=None):
        cfg = cfg or {}
        rc = cfg.get('rules', {})
        self.m = model
        self.setup = model['rules']
        self.classes = model['netclasses']
        self.default = self.classes.get('Default') or next(iter(self.classes.values()))
        self.net_class = {n: v['class'] for n, v in model['nets'].items()}
        self.dru = model.get('dru', [])
        self.via_types = via_restrictions(self.dru)
        self.dru_mode = rc.get('dru_clearance', 'netclass')
        self.custom = custom_clearances(self.dru)
        self.copper_edge = self.setup['copper_edge']
        self.hole_clearance = self.setup['hole_clearance']
        self.hole_to_hole = self.setup['hole_to_hole']
        self.min_clearance = self.setup.get('min_clearance', 0.0)
        self.regions = []
        for r in rc.get('region', []):
            self.regions.append(dict(r, _nets=rx(r.get('nets')), _fps=rx(r.get('footprints'))))
        self._fp_bbox = {f['ref']: f['bbox'] for f in model.get('footprints', [])}
        self._cache = {}

    # ---------------------------------------------------------------- net class values
    def cls(self, net):
        return self.classes.get(self.net_class.get(net, 'Default'), self.default)

    def _get(self, net, key):
        v = self.cls(net).get(key)
        return self.default.get(key) if v is None else v

    def clearance(self, a, b=None):
        """Copper clearance between nets a and b (b None/'' = unnamed copper): max of both classes, >= board min."""
        k = (a, b)
        if k in self._cache:
            return self._cache[k]
        c = max(self._get(a, 'clearance') if a is not None else 0.0,
                self._get(b, 'clearance') if b is not None else 0.0, self.min_clearance)
        if self.dru_mode == 'max' and self.custom:
            c = max([c] + [v for _, _, v in self.custom])
        self._cache[k] = c
        return c

    def width(self, net):
        return max(self._get(net, 'track'), self.setup.get('min_track', 0.0))

    def via(self, net):
        """(diameter, drill) for a net's vias."""
        return (max(self._get(net, 'via_d'), self.setup.get('min_via_d', 0.0)),
                max(self._get(net, 'via_drill'), self.setup.get('min_drill', 0.0)))

    def diff_pair(self, net):
        c = self.cls(net)
        return c.get('dp_width') or self.width(net), c.get('dp_gap')

    def max_clearance(self, nets=None):
        nets = self.net_class if nets is None else nets
        return max([self.clearance(n) for n in nets] + [self.clearance(None)])

    # ---------------------------------------------------------------- regions (opt-in fan-out widths)
    def region_at(self, net, x, y, layer=None):
        """First config region that applies to (net, point, layer), or None."""
        for r in self.regions:
            if r['_nets'] is not None and not net_match(r['_nets'], net):
                continue
            if layer and r.get('layers') and layer not in r['layers']:
                continue
            if self._in_region(r, x, y):
                return r
        return None

    def _in_region(self, r, x, y):
        if 'rect' in r:
            x0, y0, x1, y1 = r['rect']
            return x0 - 1e-9 <= x <= x1 + 1e-9 and y0 - 1e-9 <= y <= y1 + 1e-9
        if r['_fps'] is not None:
            m = r.get('margin', 0.0)
            for ref, (x0, y0, x1, y1) in self._fp_bbox.items():
                if r['_fps'].fullmatch(ref) and x0 - m <= x <= x1 + m and y0 - m <= y <= y1 + m:
                    return True
        return False

    def width_at(self, net, x, y, layer=None):
        r = self.region_at(net, x, y, layer)
        return r['width'] if r and r.get('width') else self.width(net)

    def clearance_at(self, a, b, x, y, layer=None):
        r = self.region_at(a, x, y, layer)
        c = self.clearance(a, b)
        return min(c, r['clearance']) if r and r.get('clearance') is not None else c

    def via_type_ok(self, kind='through'):
        return kind in self.via_types

    def summary(self):
        return {
            'copper_edge': self.copper_edge, 'hole_clearance': self.hole_clearance, 'hole_to_hole': self.hole_to_hole,
            'min_clearance': self.min_clearance, 'via_types': self.via_types, 'dru_clearance_mode': self.dru_mode,
            'custom_clearance_rules': [{'name': n, 'condition': c, 'min': v,
                                        'effective': self.dru_mode == 'max'} for n, c, v in self.custom],
            'regions': [{k: v for k, v in r.items() if not k.startswith('_')} for r in self.regions],
        }


def lattice_tables(step_u, step_v, w_a, w_b, clr, via_d, via_drill, hole_clr, h2h, max_k=12):
    """Exact net-to-net spacing tables on a (step_u lateral, step_v along) lattice, computed from rules.

    Returns dict:
      tt      : min |dX| same layer at every node (track-track)
      t45     : min |dX| at the step start when both step 45 deg the same way
      vt[k]   : min |dX| between a via node and another net's track node k rows away (any layer)
      vv[k]   : min |dX| between two vias of different nets k rows apart
    """
    eps = 1e-9
    need_tt = (w_a + w_b) / 2 + clr
    tt = max(1, math.ceil(need_tt / step_u - eps))
    # 45 deg same way: perpendicular distance = dX*step_u*sin(45) when step_u == step_v
    ang = math.atan2(step_v, step_u)
    t45 = max(tt, math.ceil(need_tt / (step_u * math.sin(ang)) - eps))
    # via vs track: copper-copper and hole-to-copper, whichever is larger
    w = max(w_a, w_b)
    R_vt = max(via_d / 2 + w / 2 + clr, via_drill / 2 + w / 2 + hole_clr)
    R_vv = max(via_d + clr, via_drill + h2h, via_d / 2 + via_drill / 2 + hole_clr)

    def table(R):
        t = {}
        for k in range(max_k):
            dv = k * step_v
            if dv >= R - eps:
                break
            t[k] = max(1, math.ceil(math.sqrt(R * R - dv * dv) / step_u - eps))
        return t
    vt = table(R_vt)
    # segments between track nodes may pass closer to a via than either node: tighten until every lattice
    # segment whose endpoints satisfy the table clears R_vt (fixed point).
    changed = True
    while changed:
        changed = False
        for k in range(-max_k, max_k):
            for side in (1,):
                for D in (-1, 0, 1):
                    ka, kb = k, k + 1
                    Ta, Tb = vt.get(abs(ka), 0), vt.get(abs(kb), 0)
                    for xa in range(Ta, Ta + 4):
                        xb = xa + D
                        if xb < Tb or xb < 0:
                            continue
                        from .geom import pseg
                        d = pseg((0, 0), (xa * step_u, ka * step_v), (xb * step_u, kb * step_v))
                        if d < R_vt - eps:
                            # push the closer endpoint out
                            tgt = abs(ka) if abs(ka) <= abs(kb) else abs(kb)
                            vt[tgt] = vt.get(tgt, 0) + 1
                            changed = True
                            break
                    if changed:
                        break
                if changed:
                    break
            if changed:
                break
    vv = table(R_vv)
    return {'tt': tt, 't45': t45, 'vt': vt, 'vv': vv, 'R_vt': R_vt, 'R_vv': R_vv, 'need_tt': need_tt}
