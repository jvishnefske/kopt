//! Write-back: the edits that turn the raw input model (as extracted from the KiCad board, KiCad's uuids) into an
//! output board, for `kopt/rs_bridge.py::apply_edits` on a copy of the source board.
//!
//! The canonical form (`zoo::canon`) splits tracks at junctions and merges collinear runs, giving some tracks
//! content-derived uuids KiCad does not know, so nothing is matched by uuid alone. By content:
//! * exact duplicate raw tracks (equal key: KiCad boards can carry them, the canonical form drops them) keep one
//!   copy, the others are ripped by uuid;
//! * a raw track is kept when an output track has its key, or the output tracks of its net, layer and width cover
//!   it (`guard::covered`); otherwise it is ripped by its uuid;
//! * an output track is new when no *kept* raw track has its key and the kept raw tracks do not cover it (a raw
//!   track that covers an output track but runs past where the output turns is ripped, so it cannot stand in);
//! * vias by their content key (`canon::via_key`); footprints by reference (position, rotation, side);
//! * teardrop zones of the raw model that the output no longer has (they went with their tracks) are listed as
//!   `rip_teardrops` (net + outline bounding box) for the writer.
//!
//! `check`: the edits applied to the raw model with `Model::apply` give the output board again (canonical diff).

use serde_json::{json, Value};
use std::collections::{BTreeMap, BTreeSet};

use crate::model::{Model, Track};
use crate::obstacles::{NewVia, Seg};
use crate::route::general::{Edits, Move};
use crate::zoo::canon::{self, track_key, via_key};
use crate::zoo::guard::covered;

fn bbox(z: &crate::model::Zone) -> [f64; 4] {
    let mut b = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    for p in z.outline.iter().flat_map(|p| p.outer.iter()) {
        b = [b[0].min(p.0), b[1].min(p.1), b[2].max(p.0), b[3].max(p.1)];
    }
    b
}

/// Edits (rs_bridge format) from `raw` to `out`, plus the teardrops to remove.
pub fn writeback(raw: &Model, out: &Model) -> (Edits, Vec<Value>) {
    let mut ed = Edits { engine: "zoo-writeback".into(), rip_mode: "none".into(), no_merge: true, ..Default::default() };
    // tracks
    let group = |m: &Model| {
        let mut g: BTreeMap<(String, String), Vec<usize>> = BTreeMap::new();
        for (i, t) in m.tracks.iter().enumerate() {
            g.entry((t.net.clone(), t.layer.clone())).or_default().push(i);
        }
        g
    };
    let (gr, go) = (group(raw), group(out));
    let keys_out: BTreeSet<_> = out.tracks.iter().map(track_key).collect();
    // exact duplicates on the KiCad board (equal `track_key`; the canonical form drops them, so the output never
    // has them, but every raw copy would be kept): the first stays (one without a uuid, the writer cannot rip it,
    // else the smallest uuid), the others are ripped (P1c-3, `fix_tee.py` step 1)
    let mut dup: BTreeSet<usize> = BTreeSet::new();
    for idx in gr.values() {
        let mut by: BTreeMap<_, Vec<usize>> = BTreeMap::new();
        for &i in idx {
            by.entry(track_key(&raw.tracks[i])).or_default().push(i);
        }
        for mut v in by.into_values().filter(|v| v.len() > 1) {
            v.sort_by(|&a, &b| raw.tracks[a].uuid.is_some().cmp(&raw.tracks[b].uuid.is_some()).then(raw.tracks[a].uuid.cmp(&raw.tracks[b].uuid)).then(a.cmp(&b)));
            dup.extend(v.into_iter().skip(1).filter(|&i| raw.tracks[i].uuid.is_some()));
        }
    }
    // raw tracks that stay on the board (per net and layer): only these can stand in for an output track
    let mut kept: BTreeMap<(String, String), Vec<&Track>> = BTreeMap::new();
    for (k, idx) in &gr {
        let others: Vec<&Track> = go.get(k).map(|v| v.iter().map(|&i| &out.tracks[i]).collect()).unwrap_or_default();
        for &i in idx {
            let t = &raw.tracks[i];
            if dup.contains(&i) {
                if let Some(u) = &t.uuid {
                    ed.rip_uuids.push(u.clone());
                }
                continue;
            }
            if keys_out.contains(&track_key(t)) || covered(t, &others) {
                kept.entry(k.clone()).or_default().push(t);
                continue;
            }
            match &t.uuid {
                Some(u) => ed.rip_uuids.push(u.clone()),
                // no uuid: the writer cannot rip it, it stays
                None => kept.entry(k.clone()).or_default().push(t),
            }
        }
    }
    let keys_kept: BTreeSet<_> = kept.values().flatten().map(|t| track_key(t)).collect();
    for (k, idx) in &go {
        // an output track is already on the board only when *kept* raw tracks carry it: a raw track that covers it
        // but goes further (the output turned off it) is ripped above, and the output piece must be written
        let base: Vec<&Track> = kept.get(k).cloned().unwrap_or_default();
        for &i in idx {
            let t = &out.tracks[i];
            if keys_kept.contains(&track_key(t)) || covered(t, &base) {
                continue;
            }
            ed.routes.entry(t.net.clone()).or_default().segs.push(Seg { layer: t.layer.clone(), a: t.a, b: t.b, w: t.w });
        }
    }
    // vias
    let cu = out.layer_names();
    let vk_out: BTreeSet<_> = out.vias.iter().map(via_key).collect();
    let vk_raw: BTreeSet<_> = raw.vias.iter().map(via_key).collect();
    for v in &raw.vias {
        if !vk_out.contains(&via_key(v)) {
            if let Some(u) = &v.uuid {
                ed.rip_uuids.push(u.clone());
            }
        }
    }
    for v in &out.vias {
        if vk_raw.contains(&via_key(v)) {
            continue;
        }
        let (t, b) = (cu.iter().position(|x| *x == v.top), cu.iter().position(|x| *x == v.bot));
        let layers = match (t, b) {
            (Some(0), Some(j)) if j + 1 == cu.len() => None,
            (Some(i), Some(j)) => Some(cu[i.min(j)..=i.max(j)].to_vec()),
            _ => None,
        };
        ed.routes.entry(v.net.clone()).or_default().vias.push(NewVia { xy: (v.x, v.y), d: v.d, drill: v.drill, layers });
    }
    // footprints
    // (references can repeat — logos, mounting holes, `REF**` —: a footprint only moves when no raw footprint of its
    // reference sits where it is, and a repeated reference is never moved, the writer moves by reference)
    let same = |r: &crate::model::Footprint, f: &crate::model::Footprint| (r.x - f.x).abs() <= 1e-6 && (r.y - f.y).abs() <= 1e-6 && ((r.rot - f.rot).rem_euclid(360.0) <= 1e-6 || (r.rot - f.rot).rem_euclid(360.0) >= 360.0 - 1e-6) && r.side == f.side;
    for f in &out.footprints {
        let rs: Vec<&crate::model::Footprint> = raw.footprints.iter().filter(|r| r.reference == f.reference).collect();
        if rs.len() == 1 && !same(rs[0], f) {
            ed.moves.push(Move { reference: f.reference.clone(), x: f.x, y: f.y, rot: f.rot, side: f.side.clone() });
        }
    }
    // teardrops that went
    let have: BTreeSet<(String, [i64; 4])> = out.zones.iter().filter(|z| z.teardrop).map(|z| (z.net.clone(), bbox(z).map(canon::nm))).collect();
    let tds: Vec<Value> = raw.zones.iter().filter(|z| z.teardrop && !have.contains(&(z.net.clone(), bbox(z).map(canon::nm)))).map(|z| json!({"net": z.net, "bbox": bbox(z)})).collect();
    (ed, tds)
}

/// The canonical copper difference between `Model::apply(raw, ed)` and `out` (all zero when the write-back is
/// exact).
pub fn check(raw: &Model, out: &Model, ed: &Edits) -> Value {
    let a = canon::canon(&raw.apply(ed));
    let b = canon::canon(out);
    let d = canon::diff(&a, &b);
    // the writer truncates new copper to whole nm (`apply::iu`): pieces that differ by that only are the same copper
    let (rt, at) = unmatched(d.removed_tracks.iter().map(|&i| &a.tracks[i]).collect(), d.added_tracks.iter().map(|&i| &b.tracks[i]).collect(), &|x: &Track, y: &Track| {
        x.net == y.net && x.layer == y.layer && x.mid.is_none() && y.mid.is_none() && near(x.w, y.w) && ((pnear(x.a, y.a) && pnear(x.b, y.b)) || (pnear(x.a, y.b) && pnear(x.b, y.a)))
    });
    let (rv, av) = unmatched(d.removed_vias.iter().map(|&i| &a.vias[i]).collect(), d.added_vias.iter().map(|&i| &b.vias[i]).collect(), &|x: &crate::model::Via, y: &crate::model::Via| {
        x.net == y.net && x.top == y.top && x.bot == y.bot && pnear((x.x, x.y), (y.x, y.y)) && near(x.d, y.d) && near(x.drill, y.drill)
    });
    json!({"added_tracks": at, "removed_tracks": rt, "added_vias": av, "removed_vias": rv, "moved": d.moved.len()})
}

const NM_SLACK: f64 = 2.5e-6;
fn near(x: f64, y: f64) -> bool {
    (x - y).abs() <= NM_SLACK
}
fn pnear(p: (f64, f64), q: (f64, f64)) -> bool {
    near(p.0, q.0) && near(p.1, q.1)
}

/// Counts of `xs` and `ys` left after pairing each `x` with a not yet paired equal `y` (in order: deterministic).
fn unmatched<T>(xs: Vec<&T>, ys: Vec<&T>, eq: &dyn Fn(&T, &T) -> bool) -> (usize, usize) {
    let mut used = vec![false; ys.len()];
    let mut left = 0;
    for x in xs {
        match (0..ys.len()).find(|&j| !used[j] && eq(x, ys[j])) {
            Some(j) => used[j] = true,
            None => left += 1,
        }
    }
    (left, used.iter().filter(|u| !**u).count())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::obstacles::NetRoute;
    use crate::zoo::Board;

    #[test]
    fn writes_back_by_content() {
        let mut raw = crate::zoo::fixtures::routed();
        // a second raw track continuing the first collinearly: the canonical form merges the two
        raw.tracks.push(serde_json::from_value(json!({"net": "SIG1", "layer": "F.Cu", "a": [19.175, 10.0], "b": [21.0, 10.0], "w": 0.2, "uuid": "r2"})).unwrap());
        let b = Board::new(raw.clone());
        // unchanged board: nothing to do although the canonical form merged tracks
        let (ed, td) = writeback(&raw, b.model());
        assert!(ed.rip_uuids.is_empty() && ed.routes.is_empty() && ed.moves.is_empty() && td.is_empty(), "{:?}", ed.rip_uuids);
        // rip SIG1, add a via and a track of FAST_A
        let mut e = Edits { rip_nets: vec!["SIG1".into()], rip_mode: "existing".into(), ..Default::default() };
        e.routes.insert("FAST_A".into(), NetRoute { segs: vec![Seg { layer: "B.Cu".into(), a: (20.825, 10.0), b: (20.825, 14.0), w: 0.2 }], vias: vec![NewVia { xy: (20.825, 10.0), d: 0.6, drill: 0.3, layers: None }] });
        let out = b.apply(&e);
        let (ed, _) = writeback(&raw, out.model());
        let mut rip = ed.rip_uuids.clone();
        rip.sort();
        assert_eq!(rip, vec!["r1", "r2"]);
        assert_eq!(ed.routes["FAST_A"].segs.len(), 1);
        assert_eq!(ed.routes["FAST_A"].vias.len(), 1);
        let c = check(&raw, out.model(), &ed);
        assert_eq!(c, json!({"added_tracks": 0, "removed_tracks": 0, "added_vias": 0, "removed_vias": 0, "moved": 0}));
    }

    /// The output keeps the first part of a raw track and turns off it: the raw track covers that part but runs
    /// further, so it is ripped and the part must be written as new copper (Round 1 truth on rex-live lost such
    /// pieces: KiCad saw dangling tracks the output does not have).
    #[test]
    fn partly_reused_raw_track_is_rewritten() {
        let raw = crate::zoo::fixtures::routed();
        let mut out = raw.clone();
        out.tracks = serde_json::from_value(json!([
            {"net": "SIG1", "layer": "F.Cu", "a": [10.825, 10.0], "b": [15.0, 10.0], "w": 0.2},
            {"net": "SIG1", "layer": "F.Cu", "a": [15.0, 10.0], "b": [16.0, 11.0], "w": 0.2},
            {"net": "SIG1", "layer": "F.Cu", "a": [16.0, 11.0], "b": [19.175, 10.0], "w": 0.2}
        ]))
        .unwrap();
        let (ed, _) = writeback(&raw, &out);
        assert_eq!(ed.rip_uuids, vec!["r1"]);
        assert_eq!(ed.routes["SIG1"].segs.len(), 3, "the reused piece of r1 is written too");
        assert_eq!(check(&raw, &out, &ed), json!({"added_tracks": 0, "removed_tracks": 0, "added_vias": 0, "removed_vias": 0, "moved": 0}));
        // a raw track the output covers by two pieces stays, and the pieces are not written again
        let mut out2 = raw.clone();
        out2.tracks = serde_json::from_value(json!([
            {"net": "SIG1", "layer": "F.Cu", "a": [10.825, 10.0], "b": [15.0, 10.0], "w": 0.2},
            {"net": "SIG1", "layer": "F.Cu", "a": [15.0, 10.0], "b": [19.175, 10.0], "w": 0.2}
        ]))
        .unwrap();
        let (ed2, _) = writeback(&raw, &out2);
        assert!(ed2.rip_uuids.is_empty() && ed2.routes.is_empty(), "{:?} {:?}", ed2.rip_uuids, ed2.routes.keys());
    }

    /// P1c-3 (`fix_tee.py` step 1): exact duplicate raw tracks survive the canonical form as one track; the write
    /// rips the extra copies (by uuid), keeps the first, and the check stays exact.
    #[test]
    fn duplicate_raw_tracks_are_ripped() {
        let mut raw = crate::zoo::fixtures::routed();
        let mut d = raw.tracks[0].clone();
        d.uuid = Some("r0".into());
        let mut rev = raw.tracks[0].clone();
        (rev.a, rev.b) = (rev.b, rev.a);
        rev.uuid = Some("r9".into());
        raw.tracks.push(d);
        raw.tracks.push(rev);
        let b = Board::new(raw.clone());
        assert_eq!(b.model().tracks.len(), 1, "the canonical form keeps one copy");
        let (ed, _) = writeback(&raw, b.model());
        let mut rip = ed.rip_uuids.clone();
        rip.sort();
        assert_eq!(rip, vec!["r1", "r9"], "the smallest uuid stays");
        assert!(ed.routes.is_empty());
        assert_eq!(check(&raw, b.model(), &ed), json!({"added_tracks": 0, "removed_tracks": 0, "added_vias": 0, "removed_vias": 0, "moved": 0}));
        // a copy without a uuid cannot be ripped: it is the one that stays
        let mut raw2 = crate::zoo::fixtures::routed();
        let mut nu = raw2.tracks[0].clone();
        nu.uuid = None;
        raw2.tracks.push(nu);
        let (ed2, _) = writeback(&raw2, Board::new(raw2.clone()).model());
        assert_eq!(ed2.rip_uuids, vec!["r1"]);
    }
}
