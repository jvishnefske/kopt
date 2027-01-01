//! Shortening half of two-way length matching (`kopt tune --shorten`, `[tune] shorten`).
//!
//! The meander tuner only adds length, so a group whose long members are long because of a detour (a congested
//! corridor, a tree branch) can only be matched by meandering every other member up to the longest one. Before the
//! tuner runs, each member that is more than its group's tolerance above the group's shortest member (to the same
//! far-end part), or above the group's `max` / `target`, is re-routed alone: its unlocked copper is ripped and the
//! net is routed again by the negotiated-congestion router (`route::general`) with every other net fixed, in the
//! topology its `[[bus]]` entry gives it (fly-by chain / point to point, `bus::plan`). The re-route is kept only
//! when it is legal (the legality guard drops nothing), the net stays complete, no far-end length of the net grows
//! and the longest one drops by at least `MIN_GAIN`. Longest members first; lengths from the shared length model
//! (tracks plus via barrels by stackup), so a re-route that trades track for vias is measured as such.
use std::collections::{BTreeMap, BTreeSet};

use serde::Serialize;

use super::rules::{measure, Compiled, Member};
use crate::config::Config;
use crate::length::{LengthModel, Opts, PadHit};
use crate::model::Model;
use crate::route::general::RouteOpts;
use crate::zoo::algos::pathfinder_v1::{incumbent_opts, route_board, RANK};
use crate::zoo::stages::bus::{plan, take_nets};
use crate::zoo::{guard, score, Board, Budget, Ctx};

/// a re-route must shorten the net's longest far-end path by at least this (mm)
pub const MIN_GAIN: f64 = 0.05;
/// PathFinder iterations of a single-net re-route (no other net is negotiated with)
const ITERATIONS: usize = 6;

/// What happened to one net.
#[derive(Clone, Debug, Serialize)]
pub struct Attempt {
    pub net: String,
    /// far-end part -> mm, before and after (after = before when not kept)
    pub before: BTreeMap<String, f64>,
    pub after: BTreeMap<String, f64>,
    pub kept: bool,
    pub why: String,
}

/// Per net: how far its longest membership lies above what its group allows (mm); only nets above 0.
pub fn over(c: &Compiled, members: &[Member], sel: &BTreeSet<String>) -> BTreeMap<String, f64> {
    let mut out: BTreeMap<String, f64> = BTreeMap::new();
    for cg in c.groups.iter().filter(|g| sel.contains(&g.g.name) && !g.g.no_tune) {
        let g = &cg.g;
        let tol = g.match_.or(g.pair_match).unwrap_or(0.0);
        let ends: BTreeSet<&String> = members.iter().filter(|m| m.group == g.name).filter_map(|m| m.to_ref.as_ref()).collect();
        for to in ends {
            let ms: Vec<&Member> = members.iter().filter(|m| m.group == g.name && m.to_ref.as_ref() == Some(to) && m.length.is_some()).collect();
            let lo = ms.iter().filter_map(|m| m.length).fold(f64::INFINITY, f64::min);
            for m in &ms {
                let l = m.length.unwrap_or(0.0);
                let mut cap = lo + tol;
                if let Some(t) = g.target {
                    cap = cap.min(t + tol);
                }
                if let Some(mx) = g.max {
                    cap = cap.min(mx);
                }
                if l > cap + MIN_GAIN {
                    let e = out.entry(m.net.clone()).or_insert(0.0);
                    *e = e.max(l - cap);
                }
            }
        }
    }
    out
}

/// Far-end part -> length of every member of `net` (the longest when a part is reached by several groups).
fn lengths(members: &[Member], net: &str) -> BTreeMap<String, f64> {
    let mut out: BTreeMap<String, f64> = BTreeMap::new();
    for m in members.iter().filter(|m| m.net == net) {
        if let (Some(t), Some(l)) = (&m.to_ref, m.length) {
            let e = out.entry(t.clone()).or_insert(l);
            *e = e.max(l);
        }
    }
    out
}

/// Re-route the over-long members of the `sel` groups of `raw` (see the module documentation). Returns the model
/// (`raw` with the copper of the kept nets replaced) and one attempt per candidate net.
pub fn shorten(raw: &Model, cfg: &Config, c: &Compiled, sel: &BTreeSet<String>, pad_hit: PadHit) -> anyhow::Result<(Model, Vec<Attempt>)> {
    let pl = plan(raw, cfg.bus.buses())?;
    let members = measure(&LengthModel::new(raw, Opts { pad_hit }), c);
    let mut cand: Vec<(String, f64)> = over(c, &members, sel).into_iter().collect();
    cand.sort_by(|a, b| b.1.total_cmp(&a.1).then(a.0.cmp(&b.0)));
    let ctx = Ctx::new(cfg.clone(), cfg.route.seed, Budget::unlimited());
    let mut cur = Board::new(raw.clone());
    let mut cur_members = members;
    let mut changed: BTreeSet<String> = BTreeSet::new();
    let mut log = vec![];
    for (net, _) in cand {
        let before = lengths(&cur_members, &net);
        let mut o = RouteOpts { rip: "existing".into(), iterations: ITERATIONS, partial: false, complete: false, ..incumbent_opts() };
        if let Some(ch) = pl.chains.get(&net) {
            o.chains.insert(net.clone(), ch.clone());
        }
        if let Some(ls) = pl.layers.get(&net) {
            o.net_layers.insert(net.clone(), ls.clone());
        }
        let mut at = Attempt { net: net.clone(), before: before.clone(), after: before.clone(), kept: false, why: String::new() };
        let out = route_board(&cur, &ctx, &o, None, Some(vec![net.clone()]), RANK, "shorten")?;
        let (legal, ev) = guard::legality(&cur, &out, &ctx.rules(&out));
        if !ev.is_empty() || legal.hash() != out.hash() {
            at.why = "illegal".into();
        } else if score::fast(&out, &ctx).per_net.contains_key(&net) {
            at.why = "incomplete".into();
        } else {
            let ms = measure(&LengthModel::new(out.model(), Opts { pad_hit }), c);
            let after = lengths(&ms, &net);
            let longest = |m: &BTreeMap<String, f64>| m.values().cloned().fold(0.0, f64::max);
            if after.len() < before.len() || before.iter().any(|(k, v)| after.get(k).is_none_or(|a| *a > v + 1e-3)) {
                at.why = "a far end got longer".into();
            } else if longest(&after) > longest(&before) - MIN_GAIN {
                at.why = "no shorter".into();
            } else {
                at.after = after;
                at.kept = true;
                at.why = "shorter".into();
                cur = out;
                cur_members = ms;
                changed.insert(net.clone());
            }
        }
        log.push(at);
    }
    let take = |n: &str| changed.contains(n);
    Ok((take_nets(raw, cur.model(), &take), log))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::LengthCfg;
    use serde_json::json;

    /// Two point-to-point nets U1 -> U2 on F.Cu: A0 straight, A1 with a long detour (routed copper given).
    fn detour_board() -> Model {
        let pad = |num: &str, net: &str, x: f64, y: f64| {
            json!({"num": num, "net": net, "x": x, "y": y, "w": 0.4, "h": 0.4, "layers": ["F.Cu"], "type": "smd",
            "poly": [[x - 0.2, y - 0.2], [x + 0.2, y - 0.2], [x + 0.2, y + 0.2], [x - 0.2, y + 0.2]]})
        };
        let mut p1 = vec![pad("1", "A0", 5.0, 5.0), pad("2", "A1", 5.0, 6.0)];
        let mut p2 = vec![pad("1", "A0", 20.0, 5.0), pad("2", "A1", 20.0, 6.0)];
        for i in 0..14 {
            p1.push(pad(&format!("{}", i + 3), "", 3.0, 8.0 + i as f64 * 0.8));
            p2.push(pad(&format!("{}", i + 3), "", 22.0, 8.0 + i as f64 * 0.8));
        }
        let tr = |net: &str, a: [f64; 2], b: [f64; 2]| json!({"net": net, "layer": "F.Cu", "a": a, "b": b, "w": 0.15});
        let tracks = vec![tr("A0", [5.0, 5.0], [20.0, 5.0]), tr("A1", [5.0, 6.0], [5.0, 18.0]), tr("A1", [5.0, 18.0], [20.0, 18.0]), tr("A1", [20.0, 18.0], [20.0, 6.0])];
        serde_json::from_value(json!({
            "layers": [{"id": 0, "name": "F.Cu"}, {"id": 31, "name": "B.Cu"}],
            "rules": {"copper_edge": 0.3, "hole_clearance": 0.25, "hole_to_hole": 0.25, "min_clearance": 0.0, "min_track": 0.1, "min_via_d": 0.4, "min_drill": 0.2},
            "netclasses": {"Default": {"clearance": 0.15, "track": 0.15, "via_d": 0.6, "via_drill": 0.3, "dp_width": 0.15, "dp_gap": 0.2}},
            "nets": {"A0": {"class": "Default"}, "A1": {"class": "Default"}},
            "outline": [{"outer": [[0, 0], [25, 0], [25, 22], [0, 22]], "holes": []}],
            "outline_bbox": [0, 0, 25, 22],
            "footprints": [{"ref": "U1", "x": 4.0, "y": 10.0, "side": "F", "bbox": [2.5, 4.5, 5.5, 19.5], "pads": p1},
                           {"ref": "U2", "x": 21.0, "y": 10.0, "side": "F", "bbox": [19.5, 4.5, 22.5, 19.5], "pads": p2}],
            "tracks": tracks, "vias": [], "zones": []
        }))
        .unwrap()
    }

    fn rules(tol: f64) -> Compiled {
        let t = format!("unit = \"mm\"\nfrom = \"U1\"\nto = \"U2\"\n[[group]]\nname = \"g\"\nnets = 'A\\d'\nmatch = {tol}\n");
        Compiled::new(&toml::from_str::<LengthCfg>(&t).unwrap()).unwrap()
    }

    #[test]
    fn the_detour_is_shortened_and_the_straight_net_left_alone() {
        let m = detour_board();
        let c = rules(0.5);
        let sel: BTreeSet<String> = ["g".to_string()].into();
        let ms = measure(&LengthModel::new(&m, Opts { pad_hit: PadHit::Auto }), &c);
        let ov = over(&c, &ms, &sel);
        assert_eq!(ov.keys().collect::<Vec<_>>(), vec!["A1"], "{ov:?}");
        assert!((ov["A1"] - (39.0 - 15.0 - 0.5)).abs() < 1e-6);
        let (out, log) = shorten(&m, &Config::default(), &c, &sel, PadHit::Auto).unwrap();
        assert_eq!(log.len(), 1);
        assert!(log[0].kept, "{log:?}");
        let after = lengths(&measure(&LengthModel::new(&out, Opts { pad_hit: PadHit::Auto }), &c), "A1");
        assert!(after["U2"] < 18.0, "{after:?}");
        // A0 is untouched (same tracks as the input)
        let a0 = |m: &Model| m.tracks.iter().filter(|t| t.net == "A0").map(|t| format!("{:?}", (t.a, t.b))).collect::<Vec<_>>();
        assert_eq!(a0(&out), a0(&m));
    }

    #[test]
    fn nothing_over_the_tolerance_is_a_no_op() {
        let m = detour_board();
        let c = rules(30.0);
        let sel: BTreeSet<String> = ["g".to_string()].into();
        let (out, log) = shorten(&m, &Config::default(), &c, &sel, PadHit::Auto).unwrap();
        assert!(log.is_empty());
        assert_eq!(Board::new(out).hash(), Board::new(m).hash());
    }
}
