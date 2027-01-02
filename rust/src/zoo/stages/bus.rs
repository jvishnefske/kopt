//! `bus-topology` (Pre): the `[[bus]]` nets of `kopt.toml` routed with their topology (`kopt route --bus`).
//!
//! * `fly-by`: each net is a daisy chain through the pads of `chain` in that order (controller -> first memory ->
//!   second memory -> ..., then any other pad of the net such as a termination resistor), never a Steiner tree.
//! * `point-to-point`: two-pad nets (DDR byte lanes) routed pad to pad.
//!
//! All bus nets are routed together by the negotiated-congestion router (`route::general`, the `pathfinder-v1`
//! options and blocker rounds) in its chain mode (`RouteOpts::chains`): one leg from each terminal to the next,
//! the copper of the earlier legs a wall for the later ones except within `stub` mm of the leg's terminals, so the
//! longest branch off the chain is bounded by `stub` plus the terminal's existing fan-out copper. `layers` restricts
//! the tracks of a bus to those copper layers (`RouteOpts::net_layers`; vias pass the others).
//!
//! `BusFlow` is what `kopt route --bus` runs: `bus-topology` on a share of the budget, then the preset on the rest of
//! the board, then the bus nets put back exactly as `bus-topology` left them (whatever the preset added to them would
//! be tree branches), with the legality guard dropping any of the preset's new copper that conflicts with them.
//!
//! Without `[[bus]]` entries the stage is the identity (the default config), so presets and golden hashes are
//! untouched.

use std::collections::BTreeMap;
use std::sync::Arc;

use crate::config::{net_match, rx, BusCfg};
use crate::model::Model;
use crate::route::general::{Chain, RouteOpts};
use crate::zoo::algos::pathfinder_v1::{incumbent_blockers, incumbent_opts, route_board, RANK};
use crate::zoo::registry::Registry;
use crate::zoo::{guard, Board, Ctx, Kind, Stage};

pub fn register(r: &mut Registry) {
    r.stage(BusRoute, "the [[bus]] nets routed with their topology (fly-by daisy chains, point-to-point lanes) by the negotiated router in chain mode");
}

/// What the `[[bus]]` entries ask for on a board: the nets, their chain order and stub, their layers.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Plan {
    /// net -> bus name
    pub bus_of: BTreeMap<String, String>,
    pub chains: BTreeMap<String, Chain>,
    pub layers: BTreeMap<String, Vec<String>>,
}

impl Plan {
    pub fn nets(&self) -> Vec<String> {
        self.bus_of.keys().cloned().collect()
    }
}

/// Resolve `buses` on `m`. A net matched by two buses is an error (which topology would it have?); so is a fly-by
/// bus without `chain`, or a point-to-point net with more than two pads.
pub fn plan(m: &Model, buses: &[BusCfg]) -> anyhow::Result<Plan> {
    let mut refs_of: BTreeMap<&str, Vec<&str>> = BTreeMap::new();
    for f in &m.footprints {
        for p in &f.pads {
            if !p.net.is_empty() {
                let v = refs_of.entry(p.net.as_str()).or_default();
                v.push(f.reference.as_str());
            }
        }
    }
    let mut out = Plan::default();
    for (i, b) in buses.iter().enumerate() {
        let name = if b.name.is_empty() { format!("bus{}", i + 1) } else { b.name.clone() };
        let pat = b.nets.as_deref().ok_or_else(|| anyhow::anyhow!("[[bus]] {name}: `nets` is required"))?;
        let re = rx(pat)?;
        let fly = match b.topology.as_str() {
            "fly-by" => true,
            "point-to-point" => false,
            t => anyhow::bail!("[[bus]] {name}: topology {t:?} (fly-by | point-to-point)"),
        };
        anyhow::ensure!(!fly || !b.chain.is_empty(), "[[bus]] {name}: a fly-by bus needs `chain` (footprint references, controller first)");
        for (net, refs) in &refs_of {
            if !net_match(&re, net) || refs.len() < 2 {
                continue;
            }
            if let Some(other) = out.bus_of.get(*net) {
                anyhow::bail!("net {net} is in [[bus]] {other} and {name}");
            }
            let chain: Vec<String> = if b.chain.is_empty() {
                anyhow::ensure!(refs.len() == 2, "[[bus]] {name}: point-to-point net {net} has {} pads", refs.len());
                refs.iter().map(|s| s.to_string()).collect()
            } else {
                // the chain footprints this net visits, in chain order (a lane to the second memory skips the first)
                b.chain.iter().filter(|r| refs.contains(&r.as_str())).cloned().collect()
            };
            if !fly {
                anyhow::ensure!(refs.len() == 2, "[[bus]] {name}: point-to-point net {net} has {} pads", refs.len());
            }
            out.bus_of.insert(net.to_string(), name.clone());
            out.chains.insert(net.to_string(), Chain { refs: chain, stub: b.stub });
            if let Some(ls) = &b.layers {
                out.layers.insert(net.to_string(), ls.clone());
            }
        }
    }
    Ok(out)
}

pub struct BusRoute;

impl Stage for BusRoute {
    fn name(&self) -> &str {
        "bus-topology"
    }
    fn kind(&self) -> Kind {
        Kind::Pre
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let buses = ctx.cfg.bus.buses();
        if buses.is_empty() {
            return Ok(b.clone());
        }
        let pl = plan(b.model(), buses)?;
        if pl.bus_of.is_empty() {
            return Ok(b.clone());
        }
        ctx.event(self.name(), "plan", serde_json::json!({"buses": buses.len(), "nets": pl.bus_of.len()}));
        let o = RouteOpts { chains: pl.chains.clone(), net_layers: pl.layers.clone(), ..incumbent_opts() };
        route_board(b, ctx, &o, Some(&incumbent_blockers()), Some(pl.nets()), RANK, self.name())
    }
}

/// `kopt route --bus`: `bus-topology` (`share` percent of the budget), then `inner` (the preset) on the rest, then the
/// bus nets as `bus-topology` left them (see the module documentation).
pub struct BusFlow {
    pub name: String,
    pub inner: Arc<dyn Stage>,
    pub share: u64,
}

/// `input` with the tracks, vias and teardrops of the nets `take` accepts replaced by those of `from`.
pub fn take_nets(input: &Model, from: &Model, take: &dyn Fn(&str) -> bool) -> Model {
    let mut r = input.clone();
    r.tracks = input.tracks.iter().filter(|t| !take(&t.net)).chain(from.tracks.iter().filter(|t| take(&t.net))).cloned().collect();
    r.vias = input.vias.iter().filter(|v| !take(&v.net)).chain(from.vias.iter().filter(|v| take(&v.net))).cloned().collect();
    r.zones = input.zones.iter().filter(|z| !(z.teardrop && take(&z.net))).chain(from.zones.iter().filter(|z| z.teardrop && take(&z.net))).cloned().collect();
    r
}

impl Stage for BusFlow {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        Kind::Route
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let pl = plan(b.model(), ctx.cfg.bus.buses())?;
        let units = ((ctx.budget.remaining() as u128 * self.share.min(100) as u128) / 100) as u64;
        let sub = ctx.with_budget(ctx.budget.sub(units)).with_seed(crate::zoo::mix_seed(ctx.seed, 0));
        let b1 = BusRoute.run(b, &sub)?;
        // the bus copper must be legal on its own before the preset builds around it
        let (b1, ev) = guard::legality(b, &b1, &ctx.rules(&b1));
        ctx.event(&self.name, "bus-topology", serde_json::json!({"used": sub.budget.used(), "illegal_dropped": ev.len()}));
        let b2 = self.inner.run(&b1, ctx)?;
        if pl.bus_of.is_empty() {
            return Ok(b2);
        }
        let is_bus = |n: &str| pl.bus_of.contains_key(n);
        let b3 = Board::new(take_nets(b2.model(), b1.model(), &is_bus));
        // the preset's new copper is checked against the bus copper put back; conflicting nets lose it
        let (b3, ev) = guard::legality(&b1, &b3, &ctx.rules(&b3));
        ctx.event(&self.name, "bus-kept", serde_json::json!({"nets": pl.bus_of.len(), "illegal_dropped": ev.len()}));
        Ok(b3)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::Config;
    use crate::geom::dist;
    use crate::length::{LengthModel, Opts, PadHit};
    use crate::zoo::score;
    use crate::zoo::stages::structured::tests::flyby;

    fn cfg(toml_text: &str) -> Config {
        toml::from_str(toml_text).unwrap()
    }

    fn ctx_of(c: Config) -> Ctx {
        Ctx::new(c, 1, crate::zoo::budget::Budget::unlimited())
    }

    const FLY: &str = "[[bus]]\nname = \"addr\"\nnets = 'A\\d'\ntopology = \"fly-by\"\nchain = [\"U1\", \"M1\", \"M2\", \"M3\"]\nstub = 0.5\n";

    #[test]
    fn config_forms() {
        let c = cfg(FLY);
        assert_eq!(c.bus.buses().len(), 1);
        assert_eq!(c.bus.buses()[0].chain, vec!["U1", "M1", "M2", "M3"]);
        // the legacy table form stays valid and has no [[bus]] entries
        let l = cfg("[bus.ddr]\nnets = \".*DRAM_.*\"\nends = [\"U1\", \"U2\"]\n");
        assert!(l.bus.buses().is_empty());
        assert!(matches!(l.bus, crate::config::BusSection::Legacy(ref m) if m.contains_key("ddr")));
        // unknown keys in [[bus]] are errors
        let e = toml::from_str::<Config>("[[bus]]\nnets = 'A'\nchian = [\"U1\"]\n").unwrap_err().to_string();
        assert!(e.contains("chian"), "{e}");
    }

    #[test]
    fn plan_resolves_chains_and_rejects_bad_buses() {
        let m = flyby();
        let p = plan(&m, cfg(FLY).bus.buses()).unwrap();
        assert_eq!(p.nets(), vec!["A0", "A1", "A2", "A3", "A4"]);
        assert_eq!(p.chains["A0"].refs, vec!["U1", "M1", "M2", "M3"]);
        assert!(plan(&m, cfg("[[bus]]\nnets = 'A\\d'\n").bus.buses()).unwrap_err().to_string().contains("chain"));
        assert!(plan(&m, cfg("[[bus]]\nnets = 'A\\d'\ntopology = \"point-to-point\"\n").bus.buses()).unwrap_err().to_string().contains("4 pads"));
        assert!(plan(&m, cfg("[[bus]]\nnets = 'A\\d'\ntopology = \"star\"\nchain = [\"U1\"]\n").bus.buses()).is_err());
        let two = format!("{FLY}[[bus]]\nname = \"b\"\nnets = 'A0'\nchain = [\"U1\"]\n");
        assert!(plan(&m, cfg(&two).bus.buses()).unwrap_err().to_string().contains("A0"));
    }

    /// Longest branch off the chain of `net` in `m`: every pad of the chain lies on the copper path from the first
    /// pad to the last one, within `tol` mm (measured with the length model: the path through the chain pads
    /// equals the sum of the legs).
    fn is_chain(m: &Model, net: &str, refs: &[&str]) -> bool {
        // KiCad's connectivity: a leg may end on the edge of a pad
        let lm = LengthModel::new(m, Opts { pad_hit: PadHit::Overlap });
        let pad = |r: &str| {
            let prefix = [r, "."].concat();
            lm.pads_of(net).iter().copied().find(|&p| lm.pad_name(p).starts_with(&prefix)).unwrap()
        };
        let ids: Vec<_> = refs.iter().map(|r| pad(r)).collect();
        let Some(whole) = lm.path(net, ids[0], *ids.last().unwrap()) else { return false };
        let legs: f64 = ids.windows(2).map(|w| lm.path(net, w[0], w[1]).map(|p| p.length).unwrap_or(f64::INFINITY)).sum();
        (whole.length - legs).abs() < 0.2 + 1e-9
    }

    #[test]
    fn flyby_routes_daisy_chains_not_trees() {
        let m = flyby();
        let b = Board::new(m.clone());
        let ctx = ctx_of(cfg(FLY));
        let before = score::fast(&b, &ctx).unrouted;
        let out = BusRoute.run(&b, &ctx).unwrap();
        let (legal, ev) = guard::legality(&b, &out, &ctx.rules(&out));
        assert!(ev.is_empty(), "illegal copper: {ev:?}");
        assert_eq!(legal.hash(), out.hash());
        let after = score::fast(&out, &ctx).unrouted;
        assert!(before > 0 && after == 0, "{before} -> {after}");
        for i in 0..5 {
            let n = format!("A{i}");
            assert!(is_chain(out.model(), &n, &["U1", "M1", "M2", "M3"]), "{n} is not a U1-M1-M2-M3 chain");
        }
        // the tree router on the same board is not bound to the chain (it joins each pad to the nearest copper)
        let total = |m: &Model, n: &str| m.tracks.iter().filter(|t| t.net == n).map(|t| dist(t.a, t.b)).sum::<f64>();
        assert!(total(out.model(), "A2") > 15.0);
    }

    /// U1 on top, M2 right under it, M1 far to the right: a tree joins M2 to U1 directly, the chain U1 -> M1 -> M2
    /// does not.
    fn detour() -> Model {
        let ns: Vec<String> = (0..4).map(|i| format!("A{i}")).collect();
        let r: Vec<&str> = ns.iter().map(|s| s.as_str()).collect();
        let mut part = r.clone();
        part.extend([""; 12]);
        let row = |rf: &str, x: f64, y: f64| crate::zoo::stages::structured::tests::row_fp(rf, x, y, 0.65, &part);
        crate::zoo::stages::structured::tests::board((40.0, 24.0), &r, vec![row("U1", 10.0, 4.0), row("M1", 30.0, 12.0), row("M2", 10.0, 14.0)])
    }

    #[test]
    fn chain_where_the_tree_router_branches() {
        const DET: &str = "[[bus]]\nnets = 'A\\d'\nchain = [\"U1\", \"M1\", \"M2\"]\nstub = 0.3\n";
        let b = Board::new(detour());
        let ctx = ctx_of(cfg(DET));
        let tree = crate::zoo::algos::pathfinder_v1::PathfinderV1::default().run(&b, &ctx).unwrap();
        assert_eq!(score::fast(&tree, &ctx).unrouted, 0);
        let chains = |m: &Model| (0..4).filter(|i| is_chain(m, &format!("A{i}"), &["U1", "M1", "M2"])).count();
        assert_eq!(chains(tree.model()), 0, "the tree router makes no chain here");
        let out = BusRoute.run(&b, &ctx).unwrap();
        assert_eq!(score::fast(&out, &ctx).unrouted, 0);
        assert_eq!(chains(out.model()), 4);
        assert!(guard::legality(&b, &out, &ctx.rules(&out)).1.is_empty());
    }

    #[test]
    fn layers_restrict_the_bus() {
        let m = flyby();
        let c = cfg(&format!("{FLY}layers = [\"B.Cu\"]\n"));
        let out = BusRoute.run(&Board::new(m), &ctx_of(c)).unwrap();
        let on_f = out.model().tracks.iter().filter(|t| t.net.starts_with('A') && t.layer == "F.Cu").map(|t| dist(t.a, t.b)).sum::<f64>();
        let on_b = out.model().tracks.iter().filter(|t| t.net.starts_with('A') && t.layer == "B.Cu").map(|t| dist(t.a, t.b)).sum::<f64>();
        // the pads are on F.Cu: at most the via fan-out stubs stay there
        assert!(on_b > 10.0 && on_f < 0.05 * on_b, "F {on_f} B {on_b}");
    }

    #[test]
    fn identity_without_buses_and_deterministic() {
        for m in [flyby(), crate::zoo::fixtures::routed(), crate::zoo::fixtures::crossing()] {
            let b = Board::new(m);
            assert_eq!(BusRoute.run(&b, &Ctx::plain(0)).unwrap().hash(), b.hash());
        }
        let b = Board::new(flyby());
        let h1 = BusRoute.run(&b, &ctx_of(cfg(FLY))).unwrap().hex();
        let h2 = BusRoute.run(&b, &ctx_of(cfg(FLY))).unwrap().hex();
        assert_eq!(h1, h2);
    }

    #[test]
    fn flow_keeps_the_bus_nets() {
        let b = Board::new(flyby());
        let ctx = ctx_of(cfg(FLY));
        let flow = BusFlow { name: "bus+pathfinder-v1".into(), inner: Arc::new(crate::zoo::algos::pathfinder_v1::PathfinderV1::default()), share: 60 };
        let out = flow.run(&b, &ctx).unwrap();
        let bus_only = BusRoute.run(&b, &ctx.with_seed(crate::zoo::mix_seed(1, 0))).unwrap();
        let sig = |m: &Model| {
            let mut v: Vec<String> = m.tracks.iter().filter(|t| t.net.starts_with('A')).map(|t| format!("{:?}", (t.a, t.b, &t.layer))).collect();
            v.sort();
            v
        };
        assert_eq!(sig(out.model()), sig(bus_only.model()));
    }
}
