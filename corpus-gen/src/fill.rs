//! Approximate zone fill: zone outline (clipped to the board inset by the edge clearance) minus every foreign
//! copper item grown by the clearance, islands without own-net copper removed. Same-net pads and vias are
//! joined solidly (KiCad would draw thermal spokes; the connectivity is the same). The KiCad-refilled
//! version of a synthetic model is produced by `scripts/model_to_board.py --extract`.

use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::float::single::SingleFloatOverlay;
use kopt::model::PolyH;

use crate::board::{Board, Kind, ZoneDef};
use crate::geom::{self, snap, P};

fn ring(v: &[P]) -> Vec<[f64; 2]> {
    v.iter().map(|p| [p.0, p.1]).collect()
}

pub fn fill_zone(b: &Board, z: &ZoneDef) -> std::collections::BTreeMap<String, Vec<PolyH>> {
    let mut out = std::collections::BTreeMap::new();
    let ce = b.fab.copper_edge;
    let [x0, y0, x1, y1] = b.outline;
    let inset = vec![[x0 + ce, y0 + ce], [x1 - ce, y0 + ce], [x1 - ce, y1 - ce], [x0 + ce, y1 - ce]];
    let zo = ring(&z.outline);
    let base = zo.overlay(&inset, OverlayRule::Intersect, FillRule::NonZero);
    let names = b.layer_names();
    for layer in &z.layers {
        let li = names.iter().position(|n| n == layer).unwrap();
        let _ = li;
        let mut clip: Vec<Vec<[f64; 2]>> = vec![];
        let mut anchors: Vec<P> = vec![];
        let zc = z.clearance;
        for f in &b.fps {
            for p in &f.pads {
                if !p.layers.contains(layer) {
                    continue;
                }
                let foreign = p.net != z.net || p.kind == Kind::Npth;
                if foreign {
                    let c = zc.max(b.clearance(&p.net));
                    let c = if p.kind == Kind::Npth { c.max(b.fab.hole_clearance) } else { c };
                    clip.push(ring(&geom::buffer_convex(&p.poly, c)));
                } else {
                    anchors.push(p.at);
                }
            }
        }
        for t in &b.tracks {
            if &t.layer != layer {
                continue;
            }
            if t.net != z.net {
                let c = zc.max(b.clearance(&t.net));
                clip.push(ring(&geom::capsule_poly(t.a, t.b, t.w / 2.0 + c)));
            } else {
                anchors.push(t.a);
                anchors.push(t.b);
            }
        }
        for v in &b.vias {
            if v.net != z.net {
                let c = zc.max(b.clearance(&v.net));
                clip.push(ring(&geom::circle_poly((v.x, v.y), v.d / 2.0 + c, 16)));
            } else {
                anchors.push((v.x, v.y));
            }
        }
        // higher-priority zones of other nets on this layer cut this one
        for o in &b.zones {
            if o.net != z.net && o.priority > z.priority && o.layers.contains(layer) {
                let c = zc.max(o.clearance);
                let grown: Vec<P> = geom::buffer_convex(&geom::convex_hull(o.outline.clone()), c);
                clip.push(ring(&grown));
            }
        }
        let shapes = if clip.is_empty() { base.clone() } else { base.overlay(&clip, OverlayRule::Difference, FillRule::NonZero) };
        let mut polys = vec![];
        for s in shapes {
            if s.is_empty() {
                continue;
            }
            let conv = |c: &Vec<[f64; 2]>| -> Vec<P> { c.iter().map(|q| (snap(q[0]), snap(q[1]))).collect() };
            let outer = conv(&s[0]);
            let holes: Vec<Vec<P>> = s[1..].iter().map(conv).collect();
            let inside = |p: P| geom::point_in_poly(p, &outer) && !holes.iter().any(|h| geom::point_in_poly(p, h));
            if !anchors.iter().any(|&a| inside(a)) {
                continue; // island without own-net copper: KiCad removes it (island removal "always")
            }
            polys.push(PolyH { outer, holes });
        }
        out.insert(layer.clone(), polys);
    }
    out
}
