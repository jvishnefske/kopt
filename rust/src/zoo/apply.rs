//! `Model::apply(&Edits) -> Model`: the Rust port of `kopt/rs_bridge.py::apply_edits` (+ `kopt/writer.py`).
//!
//! Order and semantics as the pcbnew writer:
//! 1. `rip_nets` with `rip_mode` `existing` (every unlocked track/via of those nets) or `area:x0,y0,x1,y1` (unlocked
//!    tracks with both ends in the area, vias with the position in it); `none` rips nothing;
//! 2. `rip_uuids`: tracks and vias with those uuids, locked ones too (pcbnew deletes them regardless);
//! 3. `moves`: footprint to (x, y), rotation `rot` (absolute, degrees), side; pads, courtyards, bbox and the
//!    footprint's rule areas move with it. A side change mirrors in y about the footprint origin and swaps F./B.
//!    layer names (inner copper layers reversed) — not verified against pcbnew (the flows here never flip);
//! 4. `copper_moves`: a track (arc: also its mid point) or via translated by (dx, dy);
//! 5. `routes`: segments (chained and collinear-merged per route unless `no_merge`, as `writer.merge_segments`;
//!    zero-length ones skipped) and vias (through, or blind/buried with `layers`); new items get uuids derived
//!    from their content (`canon::content_uuid`). A route of a net the board does not have is an error;
//! 6. `outline`: the board outline becomes that rectangle.
//!
//! Zone fills are kept as they were (last-known fills): a refill is KiCad's job, at the end of a flow. The fast
//! scorer (`zoo::score`) reads the same last-known fills, so both see one board. Coordinates are snapped to 1 nm
//! as the writer does (`writer.V`, truncated like `pcbnew.FromMM`: `iu`).

use anyhow::{bail, Result};
use std::collections::HashSet;

use crate::geom::{merge_collinear, snap, P};
use crate::model::{Footprint, Model, PolyH, Track, Via};
use crate::route::general::{Edits, Move};
use crate::zoo::canon::{track_uuid, via_uuid};

/// A coordinate as pcbnew stores what the writer hands it: `pcbnew.FromMM(snap(v))` = `int(snap(v) * 1e6)` nm,
/// truncated (so 132.95 mm becomes 132949999 nm: float noise below the nm). Kept bit-for-bit so that a board
/// applied here and one applied by pcbnew are the same board.
pub fn iu(v: f64) -> f64 {
    ((snap(v) * 1e6) as i64) as f64 / 1e6
}

fn rot(p: P, o: P, deg: f64) -> P {
    if deg == 0.0 {
        return p;
    }
    // KiCad's RotatePoint (y down): positive angles turn counter-clockwise on screen
    let (s, c) = deg.to_radians().sin_cos();
    let (x, y) = (p.0 - o.0, p.1 - o.1);
    (o.0 + x * c + y * s, o.1 - x * s + y * c)
}

fn flip_layer(name: &str, cu: &[String]) -> String {
    if let Some(i) = cu.iter().position(|x| x == name) {
        return cu[cu.len() - 1 - i].clone();
    }
    if let Some(r) = name.strip_prefix("F.") {
        return format!("B.{r}");
    }
    if let Some(r) = name.strip_prefix("B.") {
        return format!("F.{r}");
    }
    name.to_string()
}

/// Move footprint `f` as pcbnew's `writer.move_footprint` does (flip, then orientation, then position).
pub fn move_footprint(f: &mut Footprint, mv: &Move, cu: &[String], top_rule_areas: &mut [crate::model::RuleArea]) {
    let o = (f.x, f.y);
    let flip = (mv.side == "B") != (f.side == "B");
    let mut rot_deg = mv.rot - f.rot;
    if flip {
        // mirror in y about the origin (FLIP_DIRECTION_TOP_BOTTOM): the orientation becomes 180 - rot
        rot_deg = mv.rot - (180.0 - f.rot);
    }
    let d = (mv.x - o.0, mv.y - o.1);
    let tf = |p: P| -> P {
        let q = if flip { (p.0, 2.0 * o.1 - p.1) } else { p };
        let q = rot(q, o, rot_deg);
        (iu(q.0 + d.0), iu(q.1 + d.1))
    };
    let tf_poly = |pl: &mut PolyH| {
        pl.outer.iter_mut().for_each(|q| *q = tf(*q));
        for h in pl.holes.iter_mut() {
            h.iter_mut().for_each(|q| *q = tf(*q));
        }
    };
    for p in f.pads.iter_mut() {
        let c = tf((p.x, p.y));
        p.x = c.0;
        p.y = c.1;
        if let Some(poly) = p.poly.as_mut() {
            poly.iter_mut().for_each(|q| *q = tf(*q));
        }
        if let Some(per) = p.polys.take() {
            p.polys = Some(per.into_iter().map(|(l, os)| (if flip { flip_layer(&l, cu) } else { l }, os.into_iter().map(|o| o.into_iter().map(tf).collect()).collect())).collect());
        }
        if flip {
            p.layers = p.layers.iter().map(|l| if l.starts_with('*') { l.clone() } else { flip_layer(l, cu) }).collect();
            p.rot = 180.0 - p.rot;
        }
        p.rot += rot_deg;
    }
    f.courtyard.iter_mut().for_each(tf_poly);
    // the model lists a footprint's rule areas twice (in the footprint and in the board list): move both
    let own: Vec<crate::model::RuleArea> = f.rule_areas.clone();
    for ra in f.rule_areas.iter_mut() {
        ra.outline.iter_mut().for_each(tf_poly);
        if flip {
            ra.layers = ra.layers.iter().map(|l| flip_layer(l, cu)).collect();
        }
    }
    for (old, new) in own.iter().zip(f.rule_areas.iter()) {
        if let Some(t) = top_rule_areas.iter_mut().find(|r| *r == old) {
            *t = new.clone();
        }
    }
    let b = f.bbox;
    let cs = [tf((b[0], b[1])), tf((b[2], b[1])), tf((b[2], b[3])), tf((b[0], b[3]))];
    f.bbox = [
        cs.iter().map(|c| c.0).fold(f64::INFINITY, f64::min),
        cs.iter().map(|c| c.1).fold(f64::INFINITY, f64::min),
        cs.iter().map(|c| c.0).fold(f64::NEG_INFINITY, f64::max),
        cs.iter().map(|c| c.1).fold(f64::NEG_INFINITY, f64::max),
    ];
    f.x = iu(mv.x);
    f.y = iu(mv.y);
    f.rot = mv.rot;
    f.side = mv.side.clone();
}

/// The copper graphics of footprint `before` (`Model::copper` with its reference) follow its move to `after`.
fn move_footprint_copper(copper: &mut [crate::model::CopperShape], before: &Footprint, after: &Footprint, mv: &Move, cu: &[String]) {
    if before.reference.is_empty() || !copper.iter().any(|c| c.reference == before.reference) {
        return;
    }
    // the same transform as the pads: move a probe footprint whose only "pad" is each vertex
    for c in copper.iter_mut().filter(|c| c.reference == before.reference) {
        let mut probe = before.clone();
        probe.rule_areas.clear();
        probe.courtyard.clear();
        probe.pads = vec![crate::model::Pad { poly: Some(c.poly.clone()), layers: vec![c.layer.clone()], ..Default::default() }];
        move_footprint(&mut probe, mv, cu, &mut []);
        c.poly = probe.pads[0].poly.take().unwrap_or_default();
        c.layer = probe.pads[0].layers.first().cloned().unwrap_or_else(|| c.layer.clone());
    }
    let _ = after;
}

/// Teardrops go with their tracks (as KiCad's rip of the tracks, `corpus/ingest.py::_drop_teardrops`): a teardrop
/// zone whose net has no track left within its outline's bounding box is removed.
pub fn drop_orphan_teardrops(m: &mut Model, before: &std::collections::BTreeMap<String, usize>) {
    if !m.zones.iter().any(|z| z.teardrop) {
        return;
    }
    let now = track_counts(m);
    let lost: HashSet<&String> = before.iter().filter(|(n, c)| now.get(*n).copied().unwrap_or(0) < **c).map(|x| x.0).collect();
    if lost.is_empty() {
        return;
    }
    let tracks = &m.tracks;
    m.zones.retain(|z| {
        if !z.teardrop || !lost.contains(&z.net) {
            return true;
        }
        let pts = z.outline.iter().flat_map(|p| p.outer.iter());
        let (mut x0, mut y0, mut x1, mut y1) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for p in pts {
            x0 = x0.min(p.0);
            y0 = y0.min(p.1);
            x1 = x1.max(p.0);
            y1 = y1.max(p.1);
        }
        // a track of the net on the zone's layer whose bounding box meets the teardrop's
        tracks.iter().any(|t| {
            t.net == z.net && z.layers.iter().any(|l| *l == t.layer) && t.a.0.min(t.b.0) <= x1 + 1e-6 && t.a.0.max(t.b.0) >= x0 - 1e-6 && t.a.1.min(t.b.1) <= y1 + 1e-6 && t.a.1.max(t.b.1) >= y0 - 1e-6
        })
    });
}

fn track_counts(m: &Model) -> std::collections::BTreeMap<String, usize> {
    let mut c = std::collections::BTreeMap::new();
    for t in &m.tracks {
        *c.entry(t.net.clone()).or_insert(0) += 1;
    }
    c
}

/// `writer.merge_segments`: chain consecutive same-layer same-width segments, merge collinear runs.
fn merge_segments(segs: &[crate::obstacles::Seg]) -> Vec<crate::obstacles::Seg> {
    let mut runs: Vec<(String, Vec<P>, f64)> = vec![];
    for s in segs {
        match runs.last_mut() {
            Some(r) if r.0 == s.layer && r.2 == s.w && *r.1.last().unwrap() == s.a => r.1.push(s.b),
            _ => runs.push((s.layer.clone(), vec![s.a, s.b], s.w)),
        }
    }
    let mut out = vec![];
    for (l, pts, w) in runs {
        let pts = merge_collinear(&pts);
        for p in pts.windows(2) {
            out.push(crate::obstacles::Seg { layer: l.clone(), a: p[0], b: p[1], w });
        }
    }
    out
}

/// The copper `Model::apply` writes for one route: segments chained and collinear-merged (unless `no_merge`),
/// every coordinate, width, via size truncated to whole nm (`iu`), zero-length segments skipped. Check *this*
/// (not the candidate) when a check must agree bit-for-bit with the written board. Note `iu` is not idempotent
/// (about 1 % of values lose another nm on a second pass), so hand `Board::apply` the candidate, not this.
pub fn snap_route(r: &crate::obstacles::NetRoute, no_merge: bool) -> crate::obstacles::NetRoute {
    let segs = if no_merge { r.segs.clone() } else { merge_segments(&r.segs) };
    let segs = segs
        .into_iter()
        .filter_map(|s| {
            let (a, b) = ((iu(s.a.0), iu(s.a.1)), (iu(s.b.0), iu(s.b.1)));
            (a != b).then(|| crate::obstacles::Seg { layer: s.layer, a, b, w: iu(s.w) })
        })
        .collect();
    let vias = r.vias.iter().map(|v| crate::obstacles::NewVia { xy: (iu(v.xy.0), iu(v.xy.1)), d: iu(v.d), drill: iu(v.drill), layers: v.layers.clone() }).collect();
    crate::obstacles::NetRoute { segs, vias }
}

/// `snap_route` of every net (the routes as `Board::apply` with this `no_merge` writes them).
pub fn snap_routes(rt: &crate::obstacles::Routes, no_merge: bool) -> crate::obstacles::Routes {
    rt.iter().map(|(n, r)| (n.clone(), snap_route(r, no_merge))).collect()
}

impl Model {
    /// The model with `ed` applied (see the module doc of `zoo::apply`). Panics where pcbnew would raise (a route
    /// of an unknown net, a move of an unknown footprint); use `try_apply` for the error.
    pub fn apply(&self, ed: &Edits) -> Model {
        self.try_apply(ed).unwrap_or_else(|e| panic!("Model::apply: {e:#}"))
    }

    pub fn try_apply(&self, ed: &Edits) -> Result<Model> {
        let mut m = self.clone();
        let mode = if ed.rip_mode.is_empty() { "none" } else { ed.rip_mode.as_str() };
        let ripped_from: std::collections::BTreeMap<String, usize> = track_counts(&m);
        if !ed.rip_nets.is_empty() && mode != "none" {
            let nets: HashSet<&str> = ed.rip_nets.iter().map(|s| s.as_str()).collect();
            let area: Option<[f64; 4]> = match mode {
                "existing" => None,
                a if a.starts_with("area:") => {
                    let v: Vec<f64> = a[5..].split(',').filter_map(|x| x.trim().parse().ok()).collect();
                    if v.len() != 4 {
                        bail!("rip_mode {a}: four numbers expected");
                    }
                    Some([v[0], v[1], v[2], v[3]])
                }
                other => bail!("rip_mode {other}: unknown (none|existing|area:x0,y0,x1,y1)"),
            };
            let ins = |p: P| area.map(|a| a[0] <= p.0 && p.0 <= a[2] && a[1] <= p.1 && p.1 <= a[3]).unwrap_or(true);
            m.tracks.retain(|t| !(nets.contains(t.net.as_str()) && !t.locked && ins(t.a) && ins(t.b)));
            m.vias.retain(|v| !(nets.contains(v.net.as_str()) && !v.locked && ins((v.x, v.y))));
        }
        if !ed.rip_uuids.is_empty() {
            let want: HashSet<&str> = ed.rip_uuids.iter().map(|s| s.as_str()).collect();
            m.tracks.retain(|t| !t.uuid.as_deref().map(|u| want.contains(u)).unwrap_or(false));
            m.vias.retain(|v| !v.uuid.as_deref().map(|u| want.contains(u)).unwrap_or(false));
        }
        drop_orphan_teardrops(&mut m, &ripped_from);
        let cu = m.layer_names();
        for mv in &ed.moves {
            let Some(fi) = m.footprints.iter().position(|f| f.reference == mv.reference) else { bail!("move: footprint {} not on the board", mv.reference) };
            let mut f = m.footprints[fi].clone();
            let before = f.clone();
            move_footprint(&mut f, mv, &cu, &mut m.rule_areas);
            move_footprint_copper(&mut m.copper, &before, &f, mv, &cu);
            m.footprints[fi] = f;
        }
        for cmv in &ed.copper_moves {
            // pcbnew: Move(VECTOR2I(FromMM(dx), FromMM(dy))), an integer nm offset
            let d = (((cmv.dx * 1e6) as i64) as f64 / 1e6, ((cmv.dy * 1e6) as i64) as f64 / 1e6);
            let sh = |p: P| (snap(p.0 + d.0), snap(p.1 + d.1));
            for t in m.tracks.iter_mut().filter(|t| t.uuid.as_deref() == Some(cmv.uuid.as_str())) {
                t.a = sh(t.a);
                t.b = sh(t.b);
                t.mid = t.mid.map(sh);
            }
            for v in m.vias.iter_mut().filter(|v| v.uuid.as_deref() == Some(cmv.uuid.as_str())) {
                let p = sh((v.x, v.y));
                v.x = p.0;
                v.y = p.1;
            }
        }
        let (top, bot) = (cu.first().cloned().unwrap_or_default(), cu.last().cloned().unwrap_or_default());
        for (net, r) in &ed.routes {
            if !m.nets.contains_key(net) {
                bail!("route: net not on board: {net}");
            }
            let r = snap_route(r, ed.no_merge);
            for s in r.segs {
                let mut t = Track { net: net.clone(), layer: s.layer.clone(), a: s.a, b: s.b, w: s.w, locked: false, uuid: None, mid: None };
                t.uuid = Some(track_uuid(&t));
                m.tracks.push(t);
            }
            for v in &r.vias {
                let (t, b, kind) = match &v.layers {
                    Some(ls) if ls.len() >= 2 && (ls[0] != top || ls[ls.len() - 1] != bot) => (ls[0].clone(), ls[ls.len() - 1].clone(), "blind"),
                    _ => (top.clone(), bot.clone(), "through"),
                };
                let mut nv = Via { net: net.clone(), x: v.xy.0, y: v.xy.1, d: v.d, drill: v.drill, kind: kind.into(), top: t, bot: b, locked: false, uuid: None };
                nv.uuid = Some(via_uuid(&nv));
                m.vias.push(nv);
            }
        }
        if let Some([x0, y0, x1, y1]) = ed.outline {
            m.outline = vec![PolyH { outer: vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)], holes: vec![] }];
            m.outline_bbox = [x0, y0, x1, y1];
        }
        Ok(m)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::obstacles::{NetRoute, NewVia, Seg};

    #[test]
    fn rip_move_and_add() {
        let mut m = crate::zoo::fixtures::two_nets();
        m.tracks = serde_json::from_value(serde_json::json!([
            {"net": "SIG1", "layer": "F.Cu", "a": [10.825, 10.0], "b": [19.175, 10.0], "w": 0.2, "uuid": "a"},
            {"net": "GND", "layer": "F.Cu", "a": [9.175, 10.0], "b": [9.175, 5.0], "w": 0.2, "uuid": "b", "locked": true}
        ])).unwrap();
        let mut ed = Edits { rip_nets: vec!["SIG1".into(), "GND".into()], rip_mode: "existing".into(), ..Default::default() };
        let m1 = m.apply(&ed);
        assert_eq!(m1.tracks.len(), 1, "locked GND track kept");
        ed.rip_mode = "none".into();
        ed.rip_uuids = vec!["b".into()];
        assert_eq!(m.apply(&ed).tracks.len(), 1, "rip by uuid removes locked ones too");
        let mut ed = Edits { rip_mode: "none".into(), ..Default::default() };
        ed.moves.push(Move { reference: "R1".into(), x: 11.0, y: 10.0, rot: 0.0, side: "F".into() });
        let segs = vec![Seg { layer: "B.Cu".into(), a: (1.0, 1.0), b: (2.0, 1.0), w: 0.2 }, Seg { layer: "B.Cu".into(), a: (2.0, 1.0), b: (3.0, 1.0), w: 0.2 }];
        ed.routes.insert("SIG1".into(), NetRoute { segs, vias: vec![NewVia { xy: (3.0, 1.0), d: 0.6, drill: 0.3, layers: None }] });
        let m2 = m.apply(&ed);
        let r1 = m2.footprints.iter().find(|f| f.reference == "R1").unwrap();
        assert_eq!((r1.pads[0].x, r1.pads[1].x), (10.175, 11.825));
        let new: Vec<&Track> = m2.tracks.iter().filter(|t| t.layer == "B.Cu").collect();
        assert_eq!(new.len(), 1, "merged like writer.merge_segments");
        assert!(new[0].uuid.is_some() && m2.vias[0].uuid.is_some() && m2.vias[0].top == "F.Cu" && m2.vias[0].bot == "B.Cu");
        ed.no_merge = true;
        assert_eq!(m.apply(&ed).tracks.iter().filter(|t| t.layer == "B.Cu").count(), 2);
        ed.routes.insert("NOPE".into(), NetRoute::default());
        assert!(m.try_apply(&ed).is_err());
    }

    #[test]
    fn rotation_about_the_origin() {
        let mut m = crate::zoo::fixtures::two_nets();
        let ed = Edits { moves: vec![Move { reference: "R1".into(), x: 10.0, y: 10.0, rot: 90.0, side: "F".into() }], ..Default::default() };
        let m2 = m.apply(&ed);
        let r1 = m2.footprints.iter().find(|f| f.reference == "R1").unwrap();
        // pad 2 at +x turns to -y (KiCad: counter-clockwise on screen, y down)
        assert_eq!((r1.pads[1].x, r1.pads[1].y), (10.0, 9.175));
        m.footprints[0].side = "F".into();
    }
}
