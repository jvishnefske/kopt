//! Canonical form of a board model, content keys, content-derived uuids, and the copper diff of two boards.
//!
//! `canon(m)`:
//! 1. every coordinate snapped to KiCad's 1 nm grid (`geom::snap`);
//! 2. tracks: zero-length straight tracks dropped; per net and layer, every straight unlocked track split where
//!    another track of the net ends in its interior (`general::split_at_junctions`), then collinear neighbours of
//!    equal width merged at points where exactly those two tracks end and no via of the net sits
//!    (`geom::merge_collinear`), to a fixpoint; straight tracks oriented a < b; exact duplicates dropped;
//! 3. vias: exact duplicates dropped;
//! 4. tracks and vias sorted by content, footprints by reference (pad order and zone order are kept: KiCad's);
//! 5. every track / via without a uuid, and every track the merge or split made, gets a uuid derived from its
//!    content (`content_uuid`); untouched items keep theirs.
//!
//! `canon(canon(m)) == canon(m)` (test `canon_is_idempotent`). Locked tracks and arcs are never split or merged.

use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, BTreeSet, HashMap};

use crate::geom::{snap, P};
use crate::model::{Model, PolyH, Track, Via};
use crate::obstacles::Seg;

/// nm integer of a mm coordinate
#[inline]
pub fn nm(v: f64) -> i64 {
    (v * 1e6).round() as i64
}

#[inline]
fn snp(p: P) -> P {
    (snap(p.0), snap(p.1))
}

fn snap_poly(p: &mut PolyH) {
    p.outer.iter_mut().for_each(|q| *q = snp(*q));
    for h in p.holes.iter_mut() {
        h.iter_mut().for_each(|q| *q = snp(*q));
    }
}

/// Snap every coordinate of the model to 1 nm.
pub fn snap_model(m: &mut Model) {
    m.outline.iter_mut().for_each(snap_poly);
    m.edge_items.iter_mut().for_each(snap_poly);
    m.outline_bbox.iter_mut().for_each(|v| *v = snap(*v));
    for f in m.footprints.iter_mut() {
        f.x = snap(f.x);
        f.y = snap(f.y);
        f.bbox.iter_mut().for_each(|v| *v = snap(*v));
        f.courtyard.iter_mut().for_each(snap_poly);
        for ra in f.rule_areas.iter_mut() {
            ra.outline.iter_mut().for_each(snap_poly);
        }
        for p in f.pads.iter_mut() {
            p.x = snap(p.x);
            p.y = snap(p.y);
            if let Some(poly) = p.poly.as_mut() {
                poly.iter_mut().for_each(|q| *q = snp(*q));
            }
            if let Some(per) = p.polys.as_mut() {
                per.values_mut().flatten().flatten().for_each(|q| *q = snp(*q));
            }
        }
    }
    for t in m.tracks.iter_mut() {
        t.a = snp(t.a);
        t.b = snp(t.b);
        t.w = snap(t.w);
        t.mid = t.mid.map(snp);
    }
    for v in m.vias.iter_mut() {
        v.x = snap(v.x);
        v.y = snap(v.y);
        v.d = snap(v.d);
        v.drill = snap(v.drill);
    }
    for z in m.zones.iter_mut() {
        z.outline.iter_mut().for_each(snap_poly);
        for ps in z.fills.values_mut() {
            ps.iter_mut().for_each(snap_poly);
        }
    }
    for ra in m.rule_areas.iter_mut() {
        ra.outline.iter_mut().for_each(snap_poly);
    }
    for c in m.copper.iter_mut() {
        c.poly.iter_mut().for_each(|q| *q = snp(*q));
    }
}

/// Content key of a track: (net, layer, a, b, w, mid) in nm, with a <= b for straight tracks.
pub type TrackKey = (String, String, (i64, i64), (i64, i64), i64, Option<(i64, i64)>);
/// Content key of a via: (net, x, y, d, drill, top, bot) in nm.
pub type ViaKey = (String, i64, i64, i64, i64, String, String);

pub fn track_key(t: &Track) -> TrackKey {
    let (a, b) = ((nm(t.a.0), nm(t.a.1)), (nm(t.b.0), nm(t.b.1)));
    let (a, b) = if t.mid.is_none() && b < a { (b, a) } else { (a, b) };
    (t.net.clone(), t.layer.clone(), a, b, nm(t.w), t.mid.map(|q| (nm(q.0), nm(q.1))))
}

pub fn via_key(v: &Via) -> ViaKey {
    (v.net.clone(), nm(v.x), nm(v.y), nm(v.d), nm(v.drill), v.top.clone(), v.bot.clone())
}

/// A uuid (8-4-4-4-12 hex, version nibble 8) derived from `kind` and `content`: equal content, equal uuid.
pub fn content_uuid(kind: &str, content: &str) -> String {
    let mut h = Sha256::new();
    h.update(kind.as_bytes());
    h.update([0u8]);
    h.update(content.as_bytes());
    let x: String = h.finalize().iter().take(16).map(|b| format!("{b:02x}")).collect();
    format!("{}-{}-8{}-{}-{}", &x[0..8], &x[8..12], &x[13..16], &x[16..20], &x[20..32])
}

pub fn track_uuid(t: &Track) -> String {
    content_uuid("track", &format!("{:?}", track_key(t)))
}

pub fn via_uuid(v: &Via) -> String {
    content_uuid("via", &format!("{:?}", via_key(v)))
}

fn mergeable(t: &Track) -> bool {
    !t.locked && t.mid.is_none()
}

/// Split + merge of one net's tracks on one layer (indices into `ts`); returns the new list for them.
fn normalise_group(ts: Vec<Track>, via_pts: &BTreeSet<(i64, i64)>) -> Vec<Track> {
    let (fixed, free): (Vec<Track>, Vec<Track>) = ts.into_iter().partition(|t| !mergeable(t));
    // 1. split the free tracks where any track of the group (free or fixed) ends in their interior
    let mut out: Vec<Track> = vec![];
    if !free.is_empty() {
        let mut segs: Vec<Seg> = free.iter().map(|t| Seg { layer: t.layer.clone(), a: t.a, b: t.b, w: t.w }).collect();
        segs.extend(fixed.iter().map(|t| Seg { layer: t.layer.clone(), a: t.a, b: t.b, w: t.w }));
        for (i, t) in free.iter().enumerate() {
            // split this one against every other end point (fixed ones included): its parts in `split_at_junctions`
            // (O(k) per track; the split of the whole group per track was O(k^2) per track, O(k^3) per group)
            let parts = crate::route::general::split_seg_at_junctions(i, &segs);
            let mut mine: Vec<Seg> = vec![];
            let mut at = t.a;
            for p in parts {
                if p.a == at && at != t.b {
                    at = p.b;
                    mine.push(p);
                } else {
                    break;
                }
            }
            if mine.len() <= 1 {
                out.push(t.clone());
            } else {
                for p in mine {
                    let mut q = Track { a: p.a, b: p.b, uuid: None, ..t.clone() };
                    q.a = snp(q.a);
                    q.b = snp(q.b);
                    out.push(q);
                }
            }
        }
    }
    // pieces of overlapping tracks can coincide: drop exact duplicates before the degree count of the merge (a
    // duplicate pair would count as a degree-2 point and merge differently on the next pass)
    out.sort_by(|x, y| (track_key(x), x.uuid.is_none(), &x.uuid).cmp(&(track_key(y), y.uuid.is_none(), &y.uuid)));
    out.dedup_by(|b, a| track_key(a) == track_key(b));
    // 2. merge collinear neighbours at degree-2 end points (no via there), to a fixpoint
    loop {
        let mut deg: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
        let key = |p: P| (nm(p.0), nm(p.1));
        for (i, t) in out.iter().enumerate() {
            deg.entry(key(t.a)).or_default().push(i);
            deg.entry(key(t.b)).or_default().push(i);
        }
        for t in &fixed {
            deg.entry(key(t.a)).or_default().push(usize::MAX);
            deg.entry(key(t.b)).or_default().push(usize::MAX);
            if let Some(m) = t.mid {
                deg.entry(key(m)).or_default().push(usize::MAX);
            }
        }
        // deterministic: points in sorted order
        let mut pts: Vec<(&(i64, i64), &Vec<usize>)> = deg.iter().filter(|(_, v)| v.len() == 2 && v.iter().all(|&i| i != usize::MAX) && v[0] != v[1]).collect();
        pts.sort();
        let mut merged: Option<(usize, usize, Track)> = None;
        for (p, v) in pts {
            if via_pts.contains(p) {
                continue;
            }
            let (s, t) = (&out[v[0]], &out[v[1]]);
            if (s.w - t.w).abs() > 1e-12 {
                continue;
            }
            let pp = (p.0 as f64 / 1e6, p.1 as f64 / 1e6);
            let so = if key(s.a) == *p { s.b } else { s.a };
            let to = if key(t.a) == *p { t.b } else { t.a };
            let m = crate::geom::merge_collinear(&[so, pp, to]);
            if m.len() == 2 {
                let mut q = Track { a: so, b: to, uuid: None, ..s.clone() };
                if key(q.b) < key(q.a) {
                    std::mem::swap(&mut q.a, &mut q.b);
                }
                merged = Some((v[0], v[1], q));
                break;
            }
        }
        match merged {
            Some((i, j, q)) => {
                let (hi, lo) = if i > j { (i, j) } else { (j, i) };
                out.remove(hi);
                out.remove(lo);
                out.push(q);
            }
            None => break,
        }
    }
    out.extend(fixed);
    out
}

/// The canonical form of `m` (see the module doc).
pub fn canon(m: &Model) -> Model {
    let mut m = m.clone();
    snap_model(&mut m);
    // tracks
    let vias_at: BTreeMap<String, BTreeSet<(i64, i64)>> = m.vias.iter().fold(BTreeMap::new(), |mut acc, v| {
        acc.entry(v.net.clone()).or_default().insert((nm(v.x), nm(v.y)));
        acc
    });
    // exact duplicates first (the one with a uuid, the smallest uuid, is kept)
    let dedup_tracks = |ts: &mut Vec<Track>| {
        ts.sort_by(|x, y| (track_key(x), x.uuid.is_none(), &x.uuid, x.locked).cmp(&(track_key(y), y.uuid.is_none(), &y.uuid, y.locked)));
        ts.dedup_by(|b, a| track_key(a) == track_key(b));
    };
    dedup_tracks(&mut m.tracks);
    // split / merge / dedup to a fixpoint (one pass is not always stable: canon must be idempotent)
    let mut tracks = std::mem::take(&mut m.tracks);
    for _ in 0..8 {
        let before: Vec<TrackKey> = tracks.iter().map(track_key).collect();
        let mut groups: BTreeMap<(String, String), Vec<Track>> = BTreeMap::new();
        for t in tracks.drain(..) {
            if t.mid.is_none() && nm(t.a.0) == nm(t.b.0) && nm(t.a.1) == nm(t.b.1) {
                continue;
            }
            groups.entry((t.net.clone(), t.layer.clone())).or_default().push(t);
        }
        let empty = BTreeSet::new();
        for ((net, _), ts) in groups {
            tracks.extend(normalise_group(ts, vias_at.get(&net).unwrap_or(&empty)));
        }
        for t in tracks.iter_mut() {
            if t.mid.is_none() && (nm(t.b.0), nm(t.b.1)) < (nm(t.a.0), nm(t.a.1)) {
                std::mem::swap(&mut t.a, &mut t.b);
            }
            if t.uuid.is_none() {
                t.uuid = Some(track_uuid(t));
            }
        }
        dedup_tracks(&mut tracks);
        if tracks.iter().map(track_key).collect::<Vec<_>>() == before {
            break;
        }
    }
    m.tracks = tracks;
    // vias
    m.vias.sort_by(|x, y| (via_key(x), x.uuid.is_none(), &x.uuid, x.locked).cmp(&(via_key(y), y.uuid.is_none(), &y.uuid, y.locked)));
    m.vias.dedup_by(|b, a| via_key(a) == via_key(b));
    for v in m.vias.iter_mut() {
        if v.uuid.is_none() {
            v.uuid = Some(via_uuid(v));
        }
    }
    // footprints by reference (stable: equal references keep their order)
    m.footprints.sort_by(|a, b| a.reference.cmp(&b.reference));
    m
}

/// Copper difference `a -> b` by content key: what `b` added and removed relative to `a`.
#[derive(Clone, Debug, Default)]
pub struct Diff {
    /// indices into b.tracks / b.vias
    pub added_tracks: Vec<usize>,
    pub added_vias: Vec<usize>,
    /// indices into a.tracks / a.vias
    pub removed_tracks: Vec<usize>,
    pub removed_vias: Vec<usize>,
    /// references of footprints whose position, rotation or side differ
    pub moved: Vec<String>,
}

impl Diff {
    pub fn is_empty(&self) -> bool {
        self.added_tracks.is_empty() && self.added_vias.is_empty() && self.removed_tracks.is_empty() && self.removed_vias.is_empty() && self.moved.is_empty()
    }
}

pub fn diff(a: &Model, b: &Model) -> Diff {
    let ka: BTreeSet<TrackKey> = a.tracks.iter().map(track_key).collect();
    let kb: BTreeSet<TrackKey> = b.tracks.iter().map(track_key).collect();
    let va: BTreeSet<ViaKey> = a.vias.iter().map(via_key).collect();
    let vb: BTreeSet<ViaKey> = b.vias.iter().map(via_key).collect();
    let fa: HashMap<&str, (i64, i64, i64, &str)> = a.footprints.iter().map(|f| (f.reference.as_str(), (nm(f.x), nm(f.y), nm(f.rot), f.side.as_str()))).collect();
    let mut moved: Vec<String> = b
        .footprints
        .iter()
        .filter(|f| fa.get(f.reference.as_str()).map(|o| *o != (nm(f.x), nm(f.y), nm(f.rot), f.side.as_str())).unwrap_or(false))
        .map(|f| f.reference.clone())
        .collect();
    moved.sort();
    moved.dedup();
    Diff {
        added_tracks: (0..b.tracks.len()).filter(|&i| !ka.contains(&track_key(&b.tracks[i]))).collect(),
        added_vias: (0..b.vias.len()).filter(|&i| !va.contains(&via_key(&b.vias[i]))).collect(),
        removed_tracks: (0..a.tracks.len()).filter(|&i| !kb.contains(&track_key(&a.tracks[i]))).collect(),
        removed_vias: (0..a.vias.len()).filter(|&i| !vb.contains(&via_key(&a.vias[i]))).collect(),
        moved,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn tk(net: &str, a: [f64; 2], b: [f64; 2], u: &str) -> serde_json::Value {
        json!({"net": net, "layer": "F.Cu", "a": a, "b": b, "w": 0.2, "uuid": u})
    }

    pub fn messy() -> Model {
        let mut m = crate::zoo::fixtures::two_nets();
        m.tracks = serde_json::from_value(json!([
            // a straight run in three collinear pieces (merged to one), one reversed
            tk("SIG1", [10.825, 10.0], [12.0, 10.0], "t1"),
            tk("SIG1", [14.0, 10.0], [12.0, 10.0], "t2"),
            tk("SIG1", [14.0, 10.0], [19.175, 10.0], "t3"),
            // a branch ending mid-trunk at x = 16 (trunk split there after the merge)
            tk("SIG1", [16.0, 10.0], [16.0, 12.0], "t4"),
            // duplicate of t4, a zero-length one, and one with float noise and no uuid
            tk("SIG1", [16.0, 12.0], [16.0, 10.0], "t5"),
            tk("SIG1", [3.0, 3.0], [3.0, 3.0], "t6"),
            {"net": "GND", "layer": "B.Cu", "a": [1.0000000004, 2.0], "b": [5.0, 2.0], "w": 0.2}
        ]))
        .unwrap();
        m.vias = serde_json::from_value(json!([
            {"net": "GND", "x": 5.0, "y": 2.0, "d": 0.6, "drill": 0.3, "top": "F.Cu", "bot": "B.Cu"},
            {"net": "GND", "x": 5.0, "y": 2.0, "d": 0.6, "drill": 0.3, "top": "F.Cu", "bot": "B.Cu"}
        ]))
        .unwrap();
        m
    }

    #[test]
    fn canon_is_idempotent_and_normalises() {
        let m = messy();
        let c = canon(&m);
        let c2 = canon(&c);
        assert_eq!(serde_json::to_string(&c).unwrap(), serde_json::to_string(&c2).unwrap(), "canon(canon(m)) == canon(m)");
        let sig: Vec<&Track> = c.tracks.iter().filter(|t| t.net == "SIG1").collect();
        // trunk 10.825 .. 19.175 merged then split at the branch (x = 16): two trunk pieces + the branch
        assert_eq!(sig.len(), 3, "{sig:?}");
        assert!(sig.iter().any(|t| t.a == (10.825, 10.0) && t.b == (16.0, 10.0)));
        assert!(sig.iter().any(|t| t.a == (16.0, 10.0) && t.b == (19.175, 10.0)));
        assert_eq!(c.vias.len(), 1);
        assert!(c.tracks.iter().all(|t| t.uuid.is_some()));
        let g = c.tracks.iter().find(|t| t.net == "GND").unwrap();
        assert_eq!(g.a, (1.0, 2.0));
        // the branch kept a uuid of the input (t4 or its duplicate t5)
        assert!(sig.iter().any(|t| t.uuid.as_deref() == Some("t4") || t.uuid.as_deref() == Some("t5")));
        // diff against itself is empty; against the raw model it shows the merge
        assert!(diff(&c, &c2).is_empty());
        let d = diff(&canon(&crate::zoo::fixtures::two_nets()), &c);
        assert_eq!(d.added_tracks.len(), 4);
    }

    #[test]
    fn content_uuid_is_stable() {
        assert_eq!(content_uuid("track", "x"), content_uuid("track", "x"));
        assert_ne!(content_uuid("track", "x"), content_uuid("via", "x"));
        assert_eq!(content_uuid("track", "x").len(), 36);
    }

    /// Regression (canon was not idempotent on the train board `rex-pre-regions`: overlapping tracks split into duplicate pieces before the
    /// merge). Runs on the real model when it is present.
    #[test]
    fn canon_is_idempotent_on_a_real_board() {
        let p = crate::zoo::fixtures::work_corpus().join("rex419.json");
        let Ok(m) = crate::model::Model::load(&p) else { return };
        let b = crate::zoo::Board::new(m);
        let b2 = crate::zoo::Board::new(b.model().clone());
        assert_eq!(b.hex(), b2.hex());
    }

    #[test]
    fn overlapping_tracks_canon_once() {
        let mut m = crate::zoo::fixtures::two_nets();
        m.tracks = serde_json::from_value(serde_json::json!([
            {"net": "SIG1", "layer": "F.Cu", "a": [10.825, 10.0], "b": [16.0, 10.0], "w": 0.2, "uuid": "a"},
            {"net": "SIG1", "layer": "F.Cu", "a": [12.0, 10.0], "b": [19.175, 10.0], "w": 0.2, "uuid": "b"},
            {"net": "SIG1", "layer": "F.Cu", "a": [14.0, 10.0], "b": [14.0, 12.0], "w": 0.2, "uuid": "c"}
        ])).unwrap();
        let c1 = canon(&m);
        let c2 = canon(&c1);
        let k = |m: &Model| m.tracks.iter().map(track_key).collect::<Vec<_>>();
        assert_eq!(k(&c1), k(&c2));
    }
}
