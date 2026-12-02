//! IR: reachability. Which copper components of a net can be joined at all without ripping anything?
//!
//! On the `Grid` IR (same nets / layers / pitch), per net class, the free cells (`FREE` in the class mask) are
//! labelled into connected regions: 8-neighbour steps on a layer, and a through via where the class's via mask is
//! free (as the maze routers move). A copper component of a net (`conn::components` over the net's items of the
//! `Obstacles` IR, the order `greedy-lee` uses) touches the regions next to its own cells (or under them, by a
//! via); two components are reachable from each other when a chain of shared regions and own components joins
//! them. Components in different reach groups cannot be joined by any router that keeps the input copper:
//! skip them, or rip (`zoo::rip`).
//!
//! Usage: `let r = ctx.ir::<Reach>(&b, &GridParams { nets, layers, pitch: None, obs: ObsParams::default() });`
//! then `r.nets[&n].group[ci]`, `r.nets[&n].reachable(a, b)`, `r.nets[&n].isolated()`.

use std::collections::BTreeMap;

use crate::obstacles::{Item, Kind as ItemKind, Obstacles};
use crate::route::conn::{self, Dsu};
use crate::route::grid::{Grid, FREE};
use crate::zoo::ir::grid::GridParams;
use crate::zoo::{Board, Ctx, Ir};

/// Reachability of one net's copper components.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct NetReach {
    /// reach group per component (index into `conn::components` of the net's obstacle items)
    pub group: Vec<usize>,
    /// components without any usable grid cell (off-grid or fully blocked)
    pub stuck: Vec<usize>,
}

impl NetReach {
    pub fn reachable(&self, a: usize, b: usize) -> bool {
        self.group.get(a).is_some() && self.group.get(a) == self.group.get(b)
    }
    /// number of distinct reach groups (1: everything can be joined)
    pub fn groups(&self) -> usize {
        self.group.iter().collect::<std::collections::BTreeSet<_>>().len()
    }
    /// components outside the largest reach group (ties: the group of the lowest component)
    pub fn isolated(&self) -> Vec<usize> {
        let mut size: BTreeMap<usize, usize> = BTreeMap::new();
        for g in &self.group {
            *size.entry(*g).or_default() += 1;
        }
        let best = self.group.iter().max_by(|a, b| size[a].cmp(&size[b]).then(b.cmp(a))).copied();
        (0..self.group.len()).filter(|&i| Some(self.group[i]) != best).collect()
    }
    /// connections that cannot be made without ripping: groups - 1
    pub fn unreachable_connections(&self) -> usize {
        self.groups().saturating_sub(1)
    }
}

pub struct Reach {
    pub nets: BTreeMap<String, NetReach>,
}

/// Region labels of the free cells of class `k` (u32::MAX: not free).
fn label(g: &Grid, k: usize) -> Vec<u32> {
    let (nx, ny, nl) = (g.nx, g.ny, g.l);
    let plane = nx * ny;
    let mut lab = vec![u32::MAX; nl * plane];
    let mut next = 0u32;
    let mut stack = vec![];
    for s in 0..lab.len() {
        if lab[s] != u32::MAX || g.mask[k][s] != FREE {
            continue;
        }
        lab[s] = next;
        stack.push(s);
        while let Some(u) = stack.pop() {
            let (l, y, x) = g.unflat(u);
            let go = |v: usize, lab: &mut Vec<u32>, stack: &mut Vec<usize>| {
                if lab[v] == u32::MAX && g.mask[k][v] == FREE {
                    lab[v] = next;
                    stack.push(v);
                }
            };
            for (dy, dx) in [(-1i64, -1i64), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)] {
                let (yy, xx) = (y as i64 + dy, x as i64 + dx);
                if yy >= 0 && xx >= 0 && (yy as usize) < ny && (xx as usize) < nx {
                    go(g.flat(l, yy as usize, xx as usize), &mut lab, &mut stack);
                }
            }
            let c = y * nx + x;
            if g.vmask[k][c] == FREE {
                for l2 in 0..nl {
                    if l2 != l {
                        go(l2 * plane + c, &mut lab, &mut stack);
                    }
                }
            }
        }
        next += 1;
    }
    lab
}

impl Ir for Reach {
    type Params = GridParams;
    fn build(b: &Board, ctx: &Ctx, p: &GridParams) -> Reach {
        let g = ctx.ir::<Grid>(b, p);
        let obs = ctx.ir::<Obstacles>(b, &p.obs);
        let mut labels: BTreeMap<usize, Vec<u32>> = BTreeMap::new();
        let mut nets = BTreeMap::new();
        let plane = g.nx * g.ny;
        for n in &p.nets {
            let (Some(&k), Some(&ni)) = (g.cls_of.get(n), g.ni.get(n)) else { continue };
            let lab = labels.entry(k).or_insert_with(|| label(&g, k));
            let items: Vec<&Item> = obs.items.iter().filter(|it| it.net == *n).collect();
            let comps = conn::components(&items);
            // DSU over components (0..nc) and region labels (nc + region)
            let mut regs: BTreeMap<u32, usize> = BTreeMap::new();
            let mut touch: Vec<Vec<u32>> = vec![vec![]; comps.len()];
            let mut stuck = vec![];
            for (ci, comp) in comps.iter().enumerate() {
                let mut any = false;
                // the component's copper cells, then every own-net cell (mask == ni: its copper and halo) reachable
                // from them; the free regions next to those are the component's
                let mut seeds: Vec<usize> = vec![];
                for &i in comp {
                    let it = items[i];
                    if it.kind == ItemKind::Hole {
                        continue;
                    }
                    let Some(li) = it.layer.and_then(|ol| g.lmap.iter().position(|&x| x == ol)) else { continue };
                    seeds.extend(g.copper_cells(it, li).into_iter().filter(|&f| g.mask[k][f] == FREE || g.mask[k][f] == ni));
                }
                seeds.sort();
                seeds.dedup();
                let mut seen: std::collections::BTreeSet<usize> = seeds.iter().cloned().collect();
                let mut stack = seeds.clone();
                while let Some(f) = stack.pop() {
                    {
                        any = true;
                        let (l, y, x) = g.unflat(f);
                        let mut own = |v: usize, stack: &mut Vec<usize>| {
                            if g.mask[k][v] == ni && seen.insert(v) {
                                stack.push(v);
                            }
                        };
                        for (dy, dx) in [(-1i64, -1i64), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)] {
                            let (yy, xx) = (y as i64 + dy, x as i64 + dx);
                            if yy >= 0 && xx >= 0 && (yy as usize) < g.ny && (xx as usize) < g.nx {
                                own(g.flat(l, yy as usize, xx as usize), &mut stack);
                            }
                        }
                        let mut add = |v: usize| {
                            if lab[v] != u32::MAX {
                                touch[ci].push(lab[v]);
                            }
                        };
                        add(f);
                        for (dy, dx) in [(-1i64, -1i64), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)] {
                            let (yy, xx) = (y as i64 + dy, x as i64 + dx);
                            if yy >= 0 && xx >= 0 && (yy as usize) < g.ny && (xx as usize) < g.nx {
                                add(g.flat(l, yy as usize, xx as usize));
                            }
                        }
                        let c = y * g.nx + x;
                        if g.vmask[k][c] == FREE || g.vmask[k][c] == ni {
                            for l2 in 0..g.l {
                                add(l2 * plane + c);
                            }
                        }
                    }
                }
                if !any {
                    stuck.push(ci);
                }
                touch[ci].sort();
                touch[ci].dedup();
                for r in &touch[ci] {
                    let len = regs.len();
                    regs.entry(*r).or_insert(len);
                }
            }
            let nc = comps.len();
            let mut d = Dsu::new(nc + regs.len());
            for (ci, ts) in touch.iter().enumerate() {
                for r in ts {
                    d.union(ci, nc + regs[r]);
                }
            }
            // group ids: the smallest component index of each set (deterministic)
            let roots: Vec<usize> = (0..nc).map(|i| d.find(i)).collect();
            let mut first: BTreeMap<usize, usize> = BTreeMap::new();
            for (i, r) in roots.iter().enumerate() {
                first.entry(*r).or_insert(i);
            }
            nets.insert(n.clone(), NetReach { group: roots.iter().map(|r| first[r]).collect(), stuck });
        }
        Reach { nets }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::ir::obstacles::ObsParams;

    #[test]
    fn a_walled_in_pad_is_unreachable() {
        let ctx = Ctx::plain(0);
        // two_nets: SIG1 between R1 and R2 is reachable
        let b = Board::new(crate::zoo::fixtures::two_nets());
        let p = GridParams { nets: vec!["SIG1".into()], layers: vec!["F.Cu".into()], pitch: None, obs: ObsParams::default() };
        let r = ctx.ir::<Reach>(&b, &p);
        assert_eq!(r.nets["SIG1"].groups(), 1);
        // a closed ring of foreign copper around R2 pad 1 on the only layer: unreachable
        let mut m = crate::zoo::fixtures::two_nets();
        let (x, y, h) = (19.175, 10.0, 1.2);
        let ring = [(x - h, y - h), (x + h, y - h), (x + h, y + h), (x - h, y + h), (x - h, y - h)];
        m.tracks = ring.windows(2).map(|w| serde_json::from_value(serde_json::json!({"net": "GND", "layer": "F.Cu", "a": [w[0].0, w[0].1], "b": [w[1].0, w[1].1], "w": 0.3, "locked": true})).unwrap()).collect();
        let b2 = Board::new(m);
        let r2 = ctx.ir::<Reach>(&b2, &p);
        assert_eq!(r2.nets["SIG1"].groups(), 2, "{:?}", r2.nets["SIG1"]);
        assert_eq!(r2.nets["SIG1"].unreachable_connections(), 1);
        assert_eq!(r2.nets["SIG1"].isolated().len(), 1);
    }
}
