//! Rip-up helpers for any stage: which input copper blocks a net, and a rip + re-route transaction.
//!
//! * [`blockers`]: a Lee search for one net on the `Grid` IR in which cells owned by another selected net's
//!   copper are passable at a high cost; the cheapest path between two of the net's components names the nets whose
//!   unlocked tracks / vias it crosses (checked exactly against the obstacle model: a path that would cross a pad,
//!   a locked item or the board edge is no answer). Grid nets = the nets that may be ripped plus the net itself.
//! * [`transaction`]: rip the copper of `rip` (unlocked tracks and vias, `Edits` rip mode `existing`), route
//!   `first` then the ripped nets with the caller's router, and keep the result only if the fast unrouted count
//!   drops (otherwise the input board is returned). The budget is the caller's.

use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};

use crate::obstacles::{Item, Kind as ItemKind, Obstacles};
use crate::route::conn;
use crate::route::general::Edits;
use crate::route::grid::{Grid, BLOCK, FREE};
use crate::zoo::algos::greedy_lee::{realise, NONE};
use crate::zoo::ir::grid::GridParams;
use crate::zoo::ir::obstacles::ObsParams;
use crate::zoo::{derive, score, Board, Ctx};

/// What blocks one net (see the module doc).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Blockers {
    /// nets whose unlocked copper the cheapest path crosses, with the number of their items it hits
    pub nets: BTreeMap<String, usize>,
    /// grid cells of the path (for callers that want to route along it)
    pub path: Vec<usize>,
}

/// Blockers of `net` between its first component and the nearest other one (None: no such path even through other
/// nets' copper, the net is complete, or the budget ran out). `candidates`: nets that may be ripped (None: every
/// signal net). `penalty`: cost of one step through foreign copper, in grid steps (e.g. 50).
pub fn blockers(b: &Board, ctx: &Ctx, net: &str, candidates: Option<&[String]>, penalty: f64) -> Option<Blockers> {
    let m = b.model();
    let mut nets: Vec<String> = match candidates {
        Some(c) => c.to_vec(),
        None => derive::signal_nets(m),
    };
    if !nets.iter().any(|n| n == net) {
        nets.push(net.to_string());
    }
    nets.sort();
    nets.dedup();
    let layers = derive::routing_layers(m);
    let obs = ctx.ir::<Obstacles>(b, &ObsParams::default());
    let g = ctx.ir::<Grid>(b, &GridParams { nets: nets.clone(), layers, pitch: None, obs: ObsParams::default() });
    let (&k, &ni) = (g.cls_of.get(net)?, g.ni.get(net)?);
    let items: Vec<&Item> = obs.items.iter().filter(|it| it.net == net).collect();
    let comps = conn::components(&items);
    if comps.len() < 2 {
        return None;
    }
    let cells = |comp: &[usize]| -> BTreeSet<usize> {
        let mut cs = BTreeSet::new();
        for &i in comp {
            let it = items[i];
            if it.kind == ItemKind::Hole {
                continue;
            }
            if let Some(li) = it.layer.and_then(|ol| g.lmap.iter().position(|&x| x == ol)) {
                cs.extend(g.copper_cells(it, li));
            }
        }
        cs
    };
    let src = cells(&comps[0]);
    let tgt: BTreeSet<usize> = comps[1..].iter().flat_map(|c| cells(c)).collect();
    let step = |f: usize| -> Option<f64> {
        let v = g.mask[k][f];
        if v == FREE || v == ni {
            Some(0.0)
        } else if v == BLOCK {
            None
        } else {
            Some(penalty)
        }
    };
    let (nx, ny, nl) = (g.nx, g.ny, g.l);
    let plane = nx * ny;
    let size = nl * plane;
    let mut dist = vec![f64::INFINITY; size];
    let mut prev = vec![NONE; size];
    let mut heap: BinaryHeap<Reverse<(u64, usize)>> = BinaryHeap::new();
    for &s in &src {
        dist[s] = 0.0;
        heap.push(Reverse((0, s)));
    }
    let mut found = NONE;
    let mut pops = 0u64;
    while let Some(Reverse((pr, u))) = heap.pop() {
        if (pr as f64) > dist[u] * 1e6 + 0.5 {
            continue;
        }
        pops += 1;
        if pops % 1024 == 0 && !ctx.budget.spend(1024) {
            return None;
        }
        if tgt.contains(&u) {
            found = u;
            break;
        }
        let (l, y, x) = g.unflat(u);
        let du = dist[u];
        let mut relax = |v: usize, c: f64, heap: &mut BinaryHeap<Reverse<(u64, usize)>>| {
            if let Some(extra) = step(v) {
                let nd = du + c + extra;
                if nd < dist[v] {
                    dist[v] = nd;
                    prev[v] = u;
                    heap.push(Reverse(((nd * 1e6) as u64, v)));
                }
            }
        };
        for (dy, dx, c) in [(-1i64, 0i64, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, 1.5), (-1, 1, 1.5), (1, -1, 1.5), (1, 1, 1.5)] {
            let (yy, xx) = (y as i64 + dy, x as i64 + dx);
            if yy >= 0 && xx >= 0 && (yy as usize) < ny && (xx as usize) < nx {
                relax(g.flat(l, yy as usize, xx as usize), c, &mut heap);
            }
        }
        let c = y * nx + x;
        if g.vmask[k][c] != BLOCK {
            for l2 in 0..nl {
                if l2 != l {
                    relax(l2 * plane + c, 10.0, &mut heap);
                }
            }
        }
    }
    ctx.budget.spend(pops % 1024);
    if found == NONE {
        return None;
    }
    let mut path = vec![found];
    while prev[*path.last().unwrap()] != NONE {
        path.push(prev[*path.last().unwrap()]);
    }
    path.reverse();
    // exact: what the realised path hits; any hit that cannot be ripped makes the answer void
    let rules = ctx.rules(b);
    let r = realise(&g, k, &[path.clone()]);
    let mut hit: BTreeMap<String, usize> = BTreeMap::new();
    let all: Vec<usize> = (0..obs.layers.len()).collect();
    let mut bad = false;
    let mut note = |it: &Item| match it.kind {
        ItemKind::Track | ItemKind::Via if it.refd.is_empty() && nets.contains(&it.net) && it.net != net => {
            let locked = m.tracks.iter().any(|t| t.locked && t.uuid == it.tag) || m.vias.iter().any(|v| v.locked && v.uuid == it.tag);
            if locked {
                bad = true;
            } else {
                *hit.entry(it.net.clone()).or_default() += 1;
            }
        }
        ItemKind::Hole if it.refd.is_empty() && nets.contains(&it.net) => {}
        _ => bad = true,
    };
    for s in &r.segs {
        let Some(l) = obs.layer_index(&s.layer) else { continue };
        for it in obs.copper_conflicts(&crate::geom::Shape::seg(s.a, s.b), s.w / 2.0, net, l, &rules, None, false) {
            note(it);
        }
    }
    for v in &r.vias {
        for &l in &all {
            for it in obs.copper_conflicts(&crate::geom::Shape::Point(v.xy), v.d / 2.0, net, l, &rules, None, false) {
                note(it);
            }
        }
        for it in obs.hole_conflicts(v.xy, v.drill / 2.0, net, &all) {
            note(it);
        }
    }
    if bad {
        return None;
    }
    Some(Blockers { nets: hit, path })
}

/// Rip `rip`, route `first` then `rip` with `route(board, ctx, nets)`, keep it only if the fast unrouted count drops
/// (see the module doc). Returns the kept board, or the input.
pub fn transaction(b: &Board, ctx: &Ctx, first: &[String], rip: &[String], route: &dyn Fn(&Board, &Ctx, &[String]) -> anyhow::Result<Board>) -> anyhow::Result<Board> {
    let before = score::fast(b, ctx).unrouted;
    let ripped = b.try_apply(&Edits { engine: "zoo-rip".into(), rip_nets: rip.to_vec(), rip_mode: "existing".into(), ..Default::default() })?;
    let mut order: Vec<String> = first.to_vec();
    order.extend(rip.iter().filter(|n| !first.contains(n)).cloned());
    let out = route(&ripped, ctx, &order)?;
    Ok(if score::fast(&out, ctx).unrouted < before { out } else { b.clone() })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_the_track_in_the_way() {
        // SIG1 from R1.2 to R2.1 (y = 10) with a foreign unlocked track of FAST_A across its path on the only layer
        let mut m = crate::zoo::fixtures::two_nets();
        m.layers.truncate(1);
        m.tracks = vec![serde_json::from_value(serde_json::json!({"net": "FAST_A", "layer": "F.Cu", "a": [15.0, 0.3], "b": [15.0, 29.7], "w": 0.3, "uuid": "x"})).unwrap()];
        let b = Board::new(m);
        let ctx = Ctx::plain(0);
        let nets = vec!["SIG1".to_string(), "FAST_A".to_string()];
        let bl = blockers(&b, &ctx, "SIG1", Some(&nets), 50.0).expect("a path through FAST_A");
        assert_eq!(bl.nets.keys().cloned().collect::<Vec<_>>(), vec!["FAST_A".to_string()]);
        // transaction with a router that does nothing: the input comes back
        let same = transaction(&b, &ctx, &["SIG1".into()], &["FAST_A".into()], &|x: &Board, _: &Ctx, _: &[String]| Ok(x.clone())).unwrap();
        assert_eq!(same.hex(), b.hex());
    }
}
