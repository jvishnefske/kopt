//! Library: track assignment of layer-assigned global routes (the step between 3D global routing and detailed
//! routing).
//!
//! A *panel* is one tile row (horizontal edges) or tile column (vertical edges) on one routing layer. In a panel,
//! each net's maximal run of consecutive tile edges is an *iroute*: an interval of tiles `[t0, t1]` that will be
//! one straight wire from the centre of tile `t0` to the centre of tile `t1`. A panel has `K = floor(tile /
//! track pitch)` tracks at pitch `tile / K` (>= the default track pitch, so wires on distinct tracks are legal
//! side by side). Iroutes are assigned to tracks by the left-edge algorithm (sorted by left end; a track is free
//! when its last iroute ended before this one starts), which colours an interval graph with the minimum number
//! of tracks; the iroutes that start at the same tile are matched to the free tracks together by a min-cost
//! assignment (Hungarian method) whose cost is the distance of the track to the pins the iroute ends at (pin
//! alignment: fewer jogs) plus the caller's cost for obstacles on the track (`blocked`). When the panel has
//! fewer tracks than iroutes over a tile (overflow), the extra iroutes take the free-est track and are counted.

use std::collections::BTreeMap;

use crate::geom::P;
use crate::zoo::budget::Budget;
use crate::zoo::ir::global_graph::GlobalGraph;
use crate::zoo::ir::layer_assign::{Assign, Plane2};

/// One assigned wire: on routing layer `layer`, horizontal (`coord` = y, from x = `a` to `b`) or vertical
/// (`coord` = x, from y = `a` to `b`), in mm; `a < b`.
#[derive(Clone, Debug, PartialEq)]
pub struct TrackSeg {
    pub layer: usize,
    pub horiz: bool,
    pub coord: f64,
    pub a: f64,
    pub b: f64,
}

#[derive(Clone, Debug, Default, serde::Serialize)]
pub struct TaStats {
    pub panels: usize,
    pub iroutes: usize,
    /// iroutes that found no free track
    pub overflow: usize,
    /// sum of the pin-alignment cost (mm) of the assigned iroutes
    pub align_mm: f64,
}

/// Min-cost assignment of every row to a distinct column (rows <= columns). `c[i][j]` costs. Returns col per row.
pub fn hungarian(c: &[Vec<f64>]) -> Vec<usize> {
    let n = c.len();
    if n == 0 {
        return vec![];
    }
    let m = c[0].len();
    assert!(n <= m);
    let inf = f64::INFINITY;
    let mut u = vec![0.0; n + 1];
    let mut v = vec![0.0; m + 1];
    let mut p = vec![0usize; m + 1];
    let mut way = vec![0usize; m + 1];
    for i in 1..=n {
        p[0] = i;
        let mut j0 = 0;
        let mut minv = vec![inf; m + 1];
        let mut used = vec![false; m + 1];
        loop {
            used[j0] = true;
            let i0 = p[j0];
            let mut delta = inf;
            let mut j1 = 0;
            for j in 1..=m {
                if !used[j] {
                    let cur = c[i0 - 1][j - 1] - u[i0] - v[j];
                    if cur < minv[j] {
                        minv[j] = cur;
                        way[j] = j0;
                    }
                    if minv[j] < delta {
                        delta = minv[j];
                        j1 = j;
                    }
                }
            }
            for j in 0..=m {
                if used[j] {
                    u[p[j]] += delta;
                    v[j] -= delta;
                } else {
                    minv[j] -= delta;
                }
            }
            j0 = j1;
            if p[j0] == 0 {
                break;
            }
        }
        loop {
            let j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
            if j0 == 0 {
                break;
            }
        }
    }
    let mut ans = vec![0; n];
    for j in 1..=m {
        if p[j] != 0 {
            ans[p[j] - 1] = j - 1;
        }
    }
    ans
}

struct Iroute {
    net: usize,
    t0: usize,
    t1: usize,
    /// pin coordinates (across the panel) at the ends
    prefs: Vec<f64>,
}

/// Assign tracks. `asg`: layer assignment per net; `pins`: per net, (tile, point) of its terminals' attachment;
/// `blocked(net, seg)`: extra cost of a candidate wire (obstacles; 0 = free). Work charged: iroutes x tracks.
pub fn assign_tracks(gg: &GlobalGraph, p: &Plane2, asg: &BTreeMap<String, Assign>, pins: &BTreeMap<String, Vec<(usize, P)>>, blocked: &dyn Fn(&str, &TrackSeg) -> f64, budget: &Budget) -> (BTreeMap<String, Vec<TrackSeg>>, TaStats) {
    let nets: Vec<&String> = asg.keys().collect();
    // panel key: (layer, horiz, row/column index) -> per net the sorted positions along the panel
    let mut panels: BTreeMap<(usize, bool, usize), BTreeMap<usize, Vec<usize>>> = BTreeMap::new();
    for (ni, n) in nets.iter().enumerate() {
        for &(e, l) in &asg[*n].layer {
            let (a, _) = p.ends(e);
            let (tx, ty) = p.untile(a);
            let key = if p.is_h(e) { (l, true, ty) } else { (l, false, tx) };
            let pos = if p.is_h(e) { tx } else { ty };
            panels.entry(key).or_default().entry(ni).or_default().push(pos);
        }
    }
    let tile = gg.tile;
    let k = ((tile / gg.track_pitch + 1e-9).floor() as usize).max(1);
    let pitch = tile / k as f64;
    let mut out: BTreeMap<String, Vec<TrackSeg>> = BTreeMap::new();
    let mut st = TaStats::default();
    for ((l, horiz, idx), per_net) in panels {
        st.panels += 1;
        if budget.exhausted() {
            break;
        }
        // iroutes: maximal runs of consecutive edge positions (edge at pos joins tiles pos and pos + 1)
        let mut irs: Vec<Iroute> = vec![];
        for (ni, mut ps) in per_net {
            ps.sort_unstable();
            ps.dedup();
            let mut i = 0;
            while i < ps.len() {
                let mut j = i;
                while j + 1 < ps.len() && ps[j + 1] == ps[j] + 1 {
                    j += 1;
                }
                let (t0, t1) = (ps[i], ps[j] + 1);
                let tile_at = |t: usize| if horiz { p.tile(t, idx) } else { p.tile(idx, t) };
                let mut prefs = vec![];
                if let Some(pp) = pins.get(nets[ni].as_str()) {
                    for &(pt, xy) in pp {
                        if pt == tile_at(t0) || pt == tile_at(t1) {
                            prefs.push(if horiz { xy.1 } else { xy.0 });
                        }
                    }
                }
                irs.push(Iroute { net: ni, t0, t1, prefs });
                i = j + 1;
            }
        }
        irs.sort_by(|a, b| a.t0.cmp(&b.t0).then(a.t1.cmp(&b.t1)).then(a.net.cmp(&b.net)));
        st.iroutes += irs.len();
        let base = if horiz { gg.oy + idx as f64 * tile } else { gg.ox + idx as f64 * tile };
        let coord = |t: usize| base + (t as f64 + 0.5) * pitch;
        let centre = |t: usize| if horiz { gg.ox + (t as f64 + 0.5) * tile } else { gg.oy + (t as f64 + 0.5) * tile };
        let seg_of = |ir: &Iroute, tr: usize| TrackSeg { layer: l, horiz, coord: coord(tr), a: centre(ir.t0), b: centre(ir.t1) };
        // last tile used per track (None: free)
        let mut last: Vec<Option<usize>> = vec![None; k];
        let mut i = 0;
        while i < irs.len() {
            let mut j = i;
            while j < irs.len() && irs[j].t0 == irs[i].t0 {
                j += 1;
            }
            budget.spend(((j - i) * k) as u64 + 1);
            let t0 = irs[i].t0;
            let free: Vec<usize> = (0..k).filter(|&t| last[t].map(|e| e < t0).unwrap_or(true)).collect();
            let cost = |ir: &Iroute, tr: usize| -> f64 {
                let c = coord(tr);
                let al: f64 = ir.prefs.iter().map(|y| (y - c).abs()).sum();
                al + blocked(nets[ir.net], &seg_of(ir, tr))
            };
            let group: Vec<usize> = (i..j).collect();
            // longest iroutes first get the matching when the free tracks do not suffice
            let mut fit: Vec<usize> = group.clone();
            fit.sort_by(|&a, &b| (irs[b].t1 - irs[b].t0).cmp(&(irs[a].t1 - irs[a].t0)).then(a.cmp(&b)));
            let nfit = fit.len().min(free.len());
            let (matched, extra) = fit.split_at(nfit);
            let mut matched: Vec<usize> = matched.to_vec();
            matched.sort_unstable();
            let cm: Vec<Vec<f64>> = matched.iter().map(|&r| free.iter().map(|&t| cost(&irs[r], t)).collect()).collect();
            let sol = hungarian(&cm);
            for (q, &r) in matched.iter().enumerate() {
                let tr = free[sol[q]];
                last[tr] = Some(irs[r].t1);
                let ir = &irs[r];
                st.align_mm += ir.prefs.iter().map(|y| (y - coord(tr)).abs()).sum::<f64>();
                out.entry(nets[ir.net].clone()).or_default().push(seg_of(ir, tr));
            }
            for &r in extra {
                // overflow: the track that frees soonest (ties: cheapest)
                st.overflow += 1;
                let ir = &irs[r];
                let tr = (0..k).min_by(|&a, &b| last[a].cmp(&last[b]).then(cost(ir, a).partial_cmp(&cost(ir, b)).unwrap()).then(a.cmp(&b))).unwrap();
                last[tr] = Some(last[tr].unwrap_or(0).max(ir.t1));
                out.entry(nets[ir.net].clone()).or_default().push(seg_of(ir, tr));
            }
            i = j;
        }
    }
    (out, st)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::ir::global_graph::GlobalParams;
    use crate::zoo::{fixtures, Board, Ctx};

    #[test]
    fn hungarian_is_optimal_on_small_cases() {
        let c = vec![vec![4.0, 1.0, 3.0], vec![2.0, 0.0, 5.0], vec![3.0, 2.0, 2.0]];
        let a = hungarian(&c);
        let tot: f64 = a.iter().enumerate().map(|(i, &j)| c[i][j]).sum();
        assert_eq!(tot, 5.0);
        // rectangular
        let c = vec![vec![5.0, 1.0, 9.0, 0.5], vec![1.0, 5.0, 9.0, 9.0]];
        let a = hungarian(&c);
        assert_eq!(a, vec![3, 0]);
    }

    #[test]
    fn disjoint_tracks_and_alignment() {
        let b = Board::new(fixtures::crossing());
        let ctx = Ctx::plain(0);
        let gg = ctx.ir::<GlobalGraph>(&b, &GlobalParams::default());
        let p = Plane2::new(&gg);
        // three nets on row 1, layer 0: A over tiles 0..3, B 1..4 (overlaps A), C 3..5 (overlaps both at tile 3)
        let mk = |xs: std::ops::Range<usize>| Assign { layer: xs.map(|x| (p.h(x, 1), 0)).collect(), vias: vec![] };
        let mut asg = BTreeMap::new();
        asg.insert("A".to_string(), mk(0..3));
        asg.insert("B".to_string(), mk(1..4));
        asg.insert("C".to_string(), mk(3..5));
        // A's pin wants the bottom-most track of the row
        let y_low = gg.oy + gg.tile + 0.01;
        let mut pins = BTreeMap::new();
        pins.insert("A".to_string(), vec![(p.tile(0, 1), (gg.ox + 0.5 * gg.tile, y_low))]);
        let (tr, st) = assign_tracks(&gg, &p, &asg, &pins, &|_, _| 0.0, &Budget::unlimited());
        assert_eq!((st.iroutes, st.overflow), (3, 0));
        let ys: Vec<f64> = ["A", "B", "C"].iter().map(|n| tr[*n][0].coord).collect();
        assert!(ys[0] != ys[1] && ys[1] != ys[2] && ys[0] != ys[2], "{ys:?}");
        let k = (gg.tile / gg.track_pitch + 1e-9).floor();
        assert!((ys[0] - (gg.oy + gg.tile + 0.5 * gg.tile / k)).abs() < 1e-9, "A on the first track: {}", ys[0]);
        // the wire spans the tile centres
        assert!((tr["A"][0].a - (gg.ox + 0.5 * gg.tile)).abs() < 1e-9 && (tr["A"][0].b - (gg.ox + 3.5 * gg.tile)).abs() < 1e-9);
        // a blocked track is avoided
        let (tr2, _) = assign_tracks(&gg, &p, &asg, &pins, &|n, s| if n == "A" && (s.coord - ys[0]).abs() < 1e-9 { 100.0 } else { 0.0 }, &Budget::unlimited());
        assert!((tr2["A"][0].coord - ys[0]).abs() > 1e-9);
    }
}
