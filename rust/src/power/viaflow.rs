//! Via ampacity at the layer changes of a rail (port of `power_copper.py` `via_flow` = B3b `viaflow.py`): per layer
//! the net's copper splits into 8-connected components; a via or plated hole is a node of capacity = its barrel
//! ampacity (IPC-2221 external, [`via_amp`]) joining the components it touches; the maximum flow from the source
//! pads' components to the load pads' components is the current the vias can pass, and its minimum cut lists the
//! vias that limit it. A load sharing a component with a source needs no layer change ("same layer").
use super::ipc::via_amp;
use super::neck::round2;
use super::raster::{label8, PadDump, Raster};
use serde::Serialize;
use std::collections::HashMap;

pub const INFC: f64 = 1e9;

/// Edmonds-Karp on float capacities with insertion-ordered adjacency (the reference's dict-of-dicts `MaxFlow`).
#[derive(Default)]
pub struct FloatFlow {
    ids: HashMap<Node, usize>,
    adj: Vec<Vec<(usize, f64)>>,
    pos: Vec<HashMap<usize, usize>>,
}

/// A node of the via flow graph.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub enum Node {
    S,
    T,
    /// (layer, component label)
    Comp(usize, u32),
    In(usize),
    Out(usize),
}

impl FloatFlow {
    fn id(&mut self, n: &Node) -> usize {
        if let Some(&i) = self.ids.get(n) {
            return i;
        }
        let i = self.adj.len();
        self.ids.insert(n.clone(), i);
        self.adj.push(vec![]);
        self.pos.push(HashMap::new());
        i
    }
    fn arc(&mut self, u: usize, v: usize) -> usize {
        if let Some(&k) = self.pos[u].get(&v) {
            return k;
        }
        let k = self.adj[u].len();
        self.adj[u].push((v, 0.0));
        self.pos[u].insert(v, k);
        k
    }
    /// add capacity `c` to u -> v (and make sure v -> u exists)
    pub fn add(&mut self, u: &Node, v: &Node, c: f64) {
        let (a, b) = (self.id(u), self.id(v));
        let k = self.arc(a, b);
        self.adj[a][k].1 += c;
        self.arc(b, a);
    }
    /// (flow, nodes reachable from S in the final residual graph; empty when the flow is "infinite")
    pub fn run(&mut self, s: &Node, t: &Node, inf: f64) -> (f64, Vec<Node>) {
        let (s, t) = (self.id(s), self.id(t));
        let mut f = 0.0;
        loop {
            let mut par: Vec<Option<(usize, usize)>> = vec![None; self.adj.len()];
            let mut seen = vec![false; self.adj.len()];
            seen[s] = true;
            let mut q = std::collections::VecDeque::from([s]);
            while let Some(u) = q.pop_front() {
                if seen[t] {
                    break;
                }
                for (k, &(v, c)) in self.adj[u].iter().enumerate() {
                    if c > 1e-9 && !seen[v] {
                        seen[v] = true;
                        par[v] = Some((u, k));
                        q.push_back(v);
                    }
                }
            }
            if !seen[t] {
                let mut inv: Vec<Option<Node>> = vec![None; self.adj.len()];
                for (n, &i) in &self.ids {
                    inv[i] = Some(n.clone());
                }
                let reach = (0..self.adj.len()).filter(|&i| seen[i]).filter_map(|i| inv[i].clone()).collect();
                return (f, reach);
            }
            let mut m = inf;
            let mut v = t;
            while let Some((u, k)) = par[v] {
                m = m.min(self.adj[u][k].1);
                v = u;
            }
            let mut v = t;
            while let Some((u, k)) = par[v] {
                self.adj[u][k].1 -= m;
                let r = self.pos[v][&u];
                self.adj[v][r].1 += m;
                v = u;
            }
            f += m;
            if f >= inf / 2.0 {
                return (f, vec![]);
            }
        }
    }
}

/// One limiting via / plated hole of the min cut: (x, y, drill, amps).
#[derive(Clone, Debug, Serialize, PartialEq)]
pub struct CutVia {
    pub x: f64,
    pub y: f64,
    pub drill: f64,
    pub amps: f64,
    /// `REF.PAD` for a plated hole
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pad: Option<String>,
}

/// Result of the via max-flow.
#[derive(Clone, Debug, Serialize, Default)]
pub struct ViaFlow {
    /// amps the vias pass from the sources to the loads that need a layer change; None: every load is same-layer
    pub amps: Option<f64>,
    pub cut: Vec<CutVia>,
    /// loads on a source component (no layer change)
    pub same_layer: Vec<String>,
}

/// Via max-flow between `src` and `dst` pads of a net at `dt` (`plating` mm barrel copper).
pub fn via_flow(r: &Raster, src: &[&PadDump], dst: &[&PadDump], vias: &[super::raster::ViaDump], all_pads: &[PadDump], plating: f64, dt: f64) -> ViaFlow {
    let labs: Vec<Vec<u32>> = r.cu.iter().map(|m| label8(m).0).collect();
    let comp = |l: usize, x: f64, y: f64| -> Option<Node> {
        let (i, j) = r.ij(x, y);
        if i >= 0 && j >= 0 && (i as usize) < r.h && (j as usize) < r.w {
            let k = labs[l][i as usize * r.w + j as usize];
            if k > 0 {
                return Some(Node::Comp(l, k));
            }
        }
        None
    };
    let pad_comps = |p: &PadDump| -> Vec<Node> {
        let mut out: Vec<Node> = vec![];
        for (ln, poly) in &p.poly {
            let Some(l) = r.layer(ln) else { continue };
            let m = r.polys(poly);
            let mut ids: Vec<u32> = m.iter().map(|(i, j)| labs[l][i * r.w + j]).filter(|&k| k > 0).collect();
            ids.sort_unstable();
            ids.dedup();
            if ids.is_empty() {
                if let Some(Node::Comp(_, k)) = comp(l, p.x, p.y) {
                    ids.push(k);
                }
            }
            for k in ids {
                let n = Node::Comp(l, k);
                if !out.contains(&n) {
                    out.push(n);
                }
            }
        }
        out
    };
    let mut f = FloatFlow::default();
    let mut cutinfo: Vec<(Node, Node, CutVia)> = vec![];
    for (k, v) in vias.iter().enumerate() {
        let a = via_amp(v.drill, plating, dt);
        f.add(&Node::In(k), &Node::Out(k), a);
        cutinfo.push((Node::In(k), Node::Out(k), CutVia { x: round2(v.x), y: round2(v.y), drill: v.drill, amps: round2(a), pad: None }));
        for (ln, _) in &v.pad {
            if let Some(c) = r.layer(ln).and_then(|l| comp(l, v.x, v.y)) {
                f.add(&c, &Node::In(k), INFC);
                f.add(&Node::Out(k), &c, INFC);
            }
        }
    }
    let term: std::collections::HashSet<String> = src.iter().chain(dst.iter()).map(|p| p.name()).collect();
    for p in all_pads {
        if p.drill > 0.0 && !term.contains(&p.name()) {
            let k = vias.len() + cutinfo.len();
            let a = via_amp(p.drill, plating, dt);
            f.add(&Node::In(k), &Node::Out(k), a);
            cutinfo.push((Node::In(k), Node::Out(k), CutVia { x: round2(p.x), y: round2(p.y), drill: p.drill, amps: round2(a), pad: Some(p.name()) }));
            for c in pad_comps(p) {
                f.add(&c, &Node::In(k), INFC);
                f.add(&Node::Out(k), &c, INFC);
            }
        }
    }
    let mut sr: Vec<Node> = vec![];
    for p in src {
        for c in pad_comps(p) {
            if !sr.contains(&c) {
                sr.push(c);
            }
        }
    }
    let mut dr: Vec<Node> = vec![];
    let mut same = vec![];
    for p in dst {
        let c = pad_comps(p);
        if c.iter().any(|x| sr.contains(x)) {
            same.push(p.name());
        } else {
            for x in c {
                if !dr.contains(&x) {
                    dr.push(x);
                }
            }
        }
    }
    if dr.is_empty() {
        return ViaFlow { amps: None, cut: vec![], same_layer: same };
    }
    for c in &sr {
        f.add(&Node::S, c, INFC);
    }
    for c in &dr {
        f.add(c, &Node::T, INFC);
    }
    let (fl, reach) = f.run(&Node::S, &Node::T, INFC);
    let cut = cutinfo.into_iter().filter(|(a, b, _)| reach.contains(a) && !reach.contains(b)).map(|x| x.2).collect();
    ViaFlow { amps: Some(fl), cut, same_layer: same }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::power::raster::{NetDump, ViaDump};

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<Vec<[f64; 2]>> {
        vec![vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]]]
    }

    #[test]
    fn float_flow_cut() {
        let mut f = FloatFlow::default();
        f.add(&Node::S, &Node::In(0), 2.0);
        f.add(&Node::S, &Node::In(1), 1.0);
        f.add(&Node::In(0), &Node::T, 1.5);
        f.add(&Node::In(1), &Node::T, 5.0);
        let (fl, reach) = f.run(&Node::S, &Node::T, INFC);
        assert!((fl - 2.5).abs() < 1e-12);
        assert!(reach.contains(&Node::S) && reach.contains(&Node::In(0)) && !reach.contains(&Node::In(1)));
    }

    /// F.Cu source pad, B.Cu load pad, joined by two 0.3 mm vias: 2 x 1.90 A; a third via elsewhere does not count
    #[test]
    fn two_vias_in_parallel() {
        let (f, b) = ("F.Cu".to_string(), "B.Cu".to_string());
        let net = NetDump { copper: vec![(f.clone(), vec![rect(0.0, 0.0, 5.0, 2.0)]), (b.clone(), vec![rect(0.0, 0.0, 5.0, 2.0), rect(8.0, 0.0, 9.0, 1.0)])], pads: vec![], vias: vec![] };
        let layers = vec![f.clone(), b.clone()];
        let r = Raster::new(&net, &layers, 0.05, 1.0);
        let pad = |rf: &str, l: &str, x0: f64| PadDump { reference: rf.into(), num: "1".into(), value: String::new(), x: x0 + 0.5, y: 1.0, drill: 0.0, courtyard: false, layers: vec![l.into()], poly: vec![(l.into(), vec![rect(x0, 0.5, x0 + 1.0, 1.5)])] };
        let src = pad("J1", &f, 0.2);
        let dst = pad("U1", &b, 3.8);
        let via = |x: f64, y: f64| ViaDump { x, y, drill: 0.3, layers: layers.clone(), pad: vec![(f.clone(), 0.6), (b.clone(), 0.6)] };
        let vias = vec![via(2.5, 0.5), via(2.5, 1.5)];
        let vf = via_flow(&r, &[&src], &[&dst], &vias, &[], 0.025, 10.0);
        let a = vf.amps.unwrap();
        assert!((a - 2.0 * via_amp(0.3, 0.025, 10.0)).abs() < 1e-9, "{a}");
        assert_eq!(vf.cut.len(), 2);
        // a load on the source's own layer component: same layer, no flow needed
        let dst2 = pad("U2", &f, 3.8);
        let vf = via_flow(&r, &[&src], &[&dst2], &vias, &[], 0.025, 10.0);
        assert!(vf.amps.is_none() && vf.same_layer == ["U2.1"]);
    }
}
