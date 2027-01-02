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
//! `check`: the edits applied to the raw model with `Model::apply` give the output board again (canonical diff, up
//! to the writer's nm truncation: a piece one side splits or merges and the other does not is the same copper).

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
    let (ra, ab) = unmatched(d.removed_tracks.iter().map(|&i| &a.tracks[i]).collect(), d.added_tracks.iter().map(|&i| &b.tracks[i]).collect(), &|x: &Track, y: &Track| {
        x.net == y.net && x.layer == y.layer && x.mid.is_none() && y.mid.is_none() && near(x.w, y.w) && ((pnear(x.a, y.a) && pnear(x.b, y.b)) || (pnear(x.a, y.b) && pnear(x.b, y.a)))
    });
    // the truncation can also move a point across canon's 1 nm tolerances, so that one side splits a track at a
    // junction, or merges two nearly collinear pieces, where the other does not (#2): a piece left over that the
    // other side's copper of its net, layer and width covers (within the same slack) is the same copper
    let ra: Vec<&Track> = ra.into_iter().filter(|t| !covered_near(t, &b.tracks)).collect();
    let ab: Vec<&Track> = ab.into_iter().filter(|t| !covered_near(t, &a.tracks)).collect();
    let desc = |t: &Track| format!("{} {} w{} ({},{})-({},{})", t.net, t.layer, t.w, t.a.0, t.a.1, t.b.0, t.b.1);
    let detail: Vec<String> = ra.iter().map(|t| format!("removed {}", desc(t))).chain(ab.iter().map(|t| format!("added {}", desc(t)))).collect();
    let (rt, at) = (ra.len(), ab.len());
    let (rv, av) = unmatched(d.removed_vias.iter().map(|&i| &a.vias[i]).collect(), d.added_vias.iter().map(|&i| &b.vias[i]).collect(), &|x: &crate::model::Via, y: &crate::model::Via| {
        x.net == y.net && x.top == y.top && x.bot == y.bot && pnear((x.x, x.y), (y.x, y.y)) && near(x.d, y.d) && near(x.drill, y.drill)
    });
    let (rv, av) = (rv.len(), av.len());
    let mut out = json!({"added_tracks": at, "removed_tracks": rt, "added_vias": av, "removed_vias": rv, "moved": d.moved.len()});
    if !detail.is_empty() {
        out["detail"] = json!(detail);
    }
    out
}

const NM_SLACK: f64 = 2.5e-6;
fn near(x: f64, y: f64) -> bool {
    (x - y).abs() <= NM_SLACK
}
fn pnear(p: (f64, f64), q: (f64, f64)) -> bool {
    near(p.0, q.0) && near(p.1, q.1)
}

/// `t` (straight) lies on the union of the straight tracks of `cover` with its net, layer and width, within
/// `NM_SLACK` of their line and with no gap wider than that (`guard::covered` with the writer's nm slack).
fn covered_near(t: &Track, cover: &[Track]) -> bool {
    let len = crate::geom::dist(t.a, t.b);
    if t.mid.is_some() {
        return false;
    }
    if len <= NM_SLACK {
        // a piece shorter than the writer's nm slack (the truncation left a sliver where two pieces meet): the same
        // copper when the other side has copper of its net, layer and width at that point
        return cover.iter().any(|r| r.mid.is_none() && r.net == t.net && r.layer == t.layer && near(r.w, t.w) && crate::geom::pseg(t.a, r.a, r.b) <= NM_SLACK);
    }
    let (dx, dy) = ((t.b.0 - t.a.0) / len, (t.b.1 - t.a.1) / len);
    let along = |p: (f64, f64)| (p.0 - t.a.0) * dx + (p.1 - t.a.1) * dy;
    // on one line: the ends of the shorter of the two within the slack of the longer one's line (the direction of
    // a piece a few um long is too rough, at nm accuracy, to test the far end of a long track against)
    let off = |p: (f64, f64), q: (f64, f64), l: f64, x: (f64, f64)| ((x.0 - p.0) * (q.1 - p.1) - (x.1 - p.1) * (q.0 - p.0)).abs() / l;
    let same_line = |r: &Track| {
        let lr = crate::geom::dist(r.a, r.b);
        if lr >= len {
            lr > 0.0 && off(r.a, r.b, lr, t.a) <= NM_SLACK && off(r.a, r.b, lr, t.b) <= NM_SLACK
        } else {
            off(t.a, t.b, len, r.a) <= NM_SLACK && off(t.a, t.b, len, r.b) <= NM_SLACK
        }
    };
    let mut iv: Vec<(f64, f64)> = cover
        .iter()
        .filter(|r| r.mid.is_none() && r.net == t.net && r.layer == t.layer && near(r.w, t.w) && same_line(r))
        .map(|r| {
            let (u, v) = (along(r.a), along(r.b));
            (u.min(v), u.max(v))
        })
        .collect();
    iv.sort_by(|x, y| x.0.total_cmp(&y.0));
    let mut reach = 0.0;
    for (u, v) in iv {
        if u > reach + NM_SLACK {
            break;
        }
        reach = f64::max(reach, v);
    }
    reach >= len - NM_SLACK
}

/// The `xs` and `ys` left after pairing each `x` with a not yet paired equal `y` (in order: deterministic).
fn unmatched<'a, T>(xs: Vec<&'a T>, ys: Vec<&'a T>, eq: &dyn Fn(&T, &T) -> bool) -> (Vec<&'a T>, Vec<&'a T>) {
    let mut used = vec![false; ys.len()];
    let mut left = vec![];
    for x in xs {
        match (0..ys.len()).find(|&j| !used[j] && eq(x, ys[j])) {
            Some(j) => used[j] = true,
            None => left.push(x),
        }
    }
    (left, ys.into_iter().zip(used).filter(|(_, u)| !u).map(|(y, _)| y).collect())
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
        assert!(ed.rip_uuids.is_empty() && ed.routes.is_empty() && ed.moves.is_empty() && td.is_empty(), "an unchanged board needs no edits");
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
        assert!(ed2.rip_uuids.is_empty() && ed2.routes.is_empty(), "nothing to rip or route, routes for {:?}", ed2.routes.keys());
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

    /// #2: the writer truncates new copper to whole nm, which can move a point across canon's 1 nm split / merge
    /// tolerances (a junction one side splits and the other does not, two nearly collinear pieces one side merges).
    /// Routes from an unrouted board, 45-degree paths with off-grid ends and T-junctions on earlier tracks: before
    /// the fix 42 of these 3000 failed the check (`added_tracks 2 / removed_tracks 1` and the reverse). A piece the
    /// edits really leave out still fails it.
    #[test]
    fn check_tolerates_nm_truncation_at_junctions() {
        let mut seed: u64 = 0x9e37_79b9_7f4a_7c15;
        let mut rnd = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed
        };
        let exact = json!({"added_tracks": 0, "removed_tracks": 0, "added_vias": 0, "removed_vias": 0, "moved": 0});
        let raw = crate::zoo::fixtures::two_nets();
        for case in 0..3000 {
            let mut m = raw.clone();
            for _ in 0..12 {
                let start = if !m.tracks.is_empty() && rnd() % 2 == 0 {
                    let t = &m.tracks[(rnd() as usize) % m.tracks.len()];
                    let f = (rnd() % 1000) as f64 / 1000.0;
                    (t.a.0 + f * (t.b.0 - t.a.0), t.a.1 + f * (t.b.1 - t.a.1))
                } else {
                    (5.0 + (rnd() % 20000) as f64 * 0.001 + 0.0005 / 3.0, 5.0 + (rnd() % 20000) as f64 * 0.001 / 3.0)
                };
                let end = (start.0 + ((rnd() % 4000) as f64 - 2000.0) * 0.00137, start.1 + ((rnd() % 4000) as f64 - 2000.0) * 0.00113);
                for w in crate::geom::path45(start, end, rnd() % 2 == 0).windows(2) {
                    m.tracks.push(Track { net: "SIG1".into(), layer: "F.Cu".into(), a: w[0], b: w[1], w: 0.2, locked: false, uuid: None, mid: None });
                }
            }
            let out = Board::new(m);
            let (mut ed, _) = writeback(&raw, out.model());
            assert_eq!(check(&raw, out.model(), &ed), exact, "case {case}");
            // the check still sees copper the edits leave out
            if case % 100 == 0 {
                let segs = &mut ed.routes.get_mut("SIG1").unwrap().segs;
                let i = segs.iter().enumerate().max_by(|x, y| crate::geom::dist(x.1.a, x.1.b).total_cmp(&crate::geom::dist(y.1.a, y.1.b))).unwrap().0;
                segs.remove(i);
                assert_ne!(check(&raw, out.model(), &ed)["added_tracks"], json!(0), "case {case}: a dropped piece passes");
            }
        }
    }

    /// A sliver one nm long (the truncation of a junction) is covered by the other side's copper of its net.
    #[test]
    fn covered_near_accepts_a_sliver_on_other_copper() {
        let tk = |a: (f64, f64), b: (f64, f64), net: &str| Track { net: net.into(), layer: "F.Cu".into(), a, b, w: 0.5, locked: false, uuid: None, mid: None };
        let cover = vec![tk((60.0, 116.25), (70.0, 116.25), "GND")];
        assert!(covered_near(&tk((67.149999, 116.25), (67.15, 116.25), "GND"), &cover));
        assert!(!covered_near(&tk((67.149999, 116.25), (67.15, 116.25), "VCC"), &cover), "another net");
        assert!(!covered_near(&tk((67.149999, 117.25), (67.15, 117.25), "GND"), &cover), "off the copper");
    }
}
