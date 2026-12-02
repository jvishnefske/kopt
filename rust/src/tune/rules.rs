//! Length rule groups (`[length]`, rule packs `rules/*.toml`): members measured with the shared length model
//! (`crate::length`), rule verdicts per group and far-end part, and the tuning targets derived from the rules.
use regex::Regex;
use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet};

use crate::config::{net_match, rx, LengthCfg, LengthGroup, TuneCfg};
use crate::length::{Ends, LengthModel, PadId, Seg};

/// Slack of every comparison (mm), as the pytest's `+ 1e-6`.
pub const EPS: f64 = 1e-6;

/// Default patterns of `[length]`.
pub const FROM: &str = "U1";
pub const TO: &str = r"U\d+";
pub const SERIES: &str = r"R\d+";
pub const POWER: &str = r"\+.*|GND.*|VSS.*|VCC.*|VDD.*|VBUS.*|VIN.*";

/// A rule set with its patterns compiled (lengths in mm).
pub struct Compiled {
    pub cfg: LengthCfg,
    pub groups: Vec<CGroup>,
    pub series: Regex,
    pub power: Regex,
}

pub struct CGroup {
    pub g: LengthGroup,
    pub nets: Regex,
    pub from: Regex,
    pub to: Regex,
    pub clock: Option<Regex>,
}

impl Compiled {
    pub fn new(cfg: &LengthCfg) -> anyhow::Result<Compiled> {
        let mut cfg = cfg.in_mm()?;
        cfg.validate()?;
        let from = cfg.from.clone().unwrap_or_else(|| FROM.into());
        let to = cfg.to.clone().unwrap_or_else(|| TO.into());
        let groups = cfg
            .group
            .iter()
            .map(|g| {
                Ok(CGroup {
                    nets: rx(g.nets.as_deref().unwrap_or(""))?,
                    from: rx(g.from.as_deref().unwrap_or(&from))?,
                    to: rx(g.to.as_deref().unwrap_or(&to))?,
                    clock: g.clock.as_deref().map(rx).transpose()?,
                    g: g.clone(),
                })
            })
            .collect::<anyhow::Result<Vec<_>>>()?;
        Ok(Compiled { series: rx(cfg.series_refs.as_deref().unwrap_or(SERIES))?, power: rx(cfg.power_nets.as_deref().unwrap_or(POWER))?, groups, cfg })
    }

    pub fn group(&self, name: &str) -> Option<&CGroup> {
        self.groups.iter().find(|g| g.g.name == name)
    }

    /// The differential-pair mate of `net` among `nets` (by `pair_suffixes`) and whether `net` is the P side.
    pub fn mate<'n>(&self, net: &str, nets: &'n [String]) -> Option<(&'n String, bool)> {
        for [p, n] in &self.cfg.pair_suffixes {
            for (a, b, is_p) in [(p, n, true), (n, p, false)] {
                if let Some(stem) = net.strip_suffix(a.as_str()) {
                    let want = format!("{stem}{b}");
                    if let Some(m) = nets.iter().find(|x| **x == want) {
                        return Some((m, is_p));
                    }
                }
            }
        }
        None
    }
}

/// A measured member: one net of a group, from its `from` pad to one far-end pad.
#[derive(Clone, Debug, Serialize)]
pub struct Member {
    pub group: String,
    pub net: String,
    pub from: String,
    /// far-end pad `REF.NUM` (None: the net reaches no far-end part)
    pub to: Option<String>,
    pub to_ref: Option<String>,
    /// mm end to end (None: not connected by the routing)
    pub length: Option<f64>,
    pub barrel: f64,
    pub stub: f64,
    pub series: Vec<String>,
    pub segs: Vec<Seg>,
    #[serde(skip)]
    pub entry: Option<PadId>,
}

impl Member {
    pub fn short(&self) -> &str {
        crate::config::short_net(&self.net)
    }
}

/// `D10` after `D9`.
pub fn natkey(s: &str) -> Vec<(String, u64)> {
    let re = Regex::new(r"(\d+)|(\D+)").expect("static");
    re.captures_iter(s).map(|c| match c.get(1) {
        Some(d) => (String::new(), d.as_str().parse().unwrap_or(0)),
        None => (c[2].to_string(), 0),
    }).collect()
}

/// Every member of every group on the board.
pub fn measure(lm: &LengthModel, c: &Compiled) -> Vec<Member> {
    let m = lm.m;
    let mut out = vec![];
    for g in &c.groups {
        let mut nets: Vec<&String> = m.nets.keys().filter(|n| net_match(&g.nets, n)).collect();
        // nets that only appear on pads / tracks (older models without a net table)
        if nets.is_empty() {
            let mut s: BTreeSet<&String> = BTreeSet::new();
            s.extend(m.footprints.iter().flat_map(|f| f.pads.iter().map(|p| &p.net)).filter(|n| !n.is_empty() && net_match(&g.nets, n)));
            nets = s.into_iter().collect();
        }
        nets.sort_by_key(|n| natkey(crate::config::short_net(n)));
        let ends = Ends { from: &g.from, to: &g.to, series: &c.series, series_max: c.cfg.series_max, power: &c.power };
        for net in nets {
            let entries: Vec<PadId> = lm.pads_of(net).iter().copied().filter(|p| {
                let f = &m.footprints[p.fp];
                !f.attrs.dnp && g.from.is_match(&f.reference)
            }).collect();
            for e in entries {
                let bs = lm.branches(net, e, &ends);
                if bs.is_empty() {
                    out.push(Member { group: g.g.name.clone(), net: net.clone(), from: lm.pad_name(e), to: None, to_ref: None, length: None, barrel: 0.0, stub: lm.total(net), series: vec![], segs: vec![], entry: Some(e) });
                }
                for b in bs {
                    out.push(Member {
                        group: g.g.name.clone(),
                        net: net.clone(),
                        from: lm.pad_name(e),
                        to: Some(b.to.clone()),
                        to_ref: Some(b.to_ref.clone()),
                        length: b.length(),
                        barrel: b.barrel(),
                        stub: b.stub(),
                        series: b.series(),
                        segs: b.segs.clone(),
                        entry: Some(e),
                    });
                }
            }
        }
    }
    out
}

/// One rule verdict.
#[derive(Clone, Debug, Serialize)]
pub struct RuleResult {
    pub group: String,
    /// routed | max | min | match | pair_match | ref_max | ref_min | clock_match
    pub rule: String,
    /// far-end part (None: the whole group)
    pub to: Option<String>,
    pub pass: bool,
    /// the measured quantity (mm): longest / shortest member, spread, worst pair skew, worst clock deviation
    pub value: Option<f64>,
    /// the limit it is compared with (mm)
    pub limit: Option<f64>,
    pub detail: String,
}

/// A group's members and verdicts.
#[derive(Clone, Debug, Serialize)]
pub struct GroupReport {
    pub name: String,
    pub pass: bool,
    /// no member on the board (e.g. an unused byte lane): no rules
    pub skipped: bool,
    pub members: Vec<Member>,
    pub rules: Vec<RuleResult>,
}

fn mil(v: f64) -> String {
    format!("{v:.3} mm ({:.1} mil)", v / crate::length::MIL)
}

/// The reference length R of group `g` to far-end `to`: the shortest routed member of its `ref` group.
fn reference(c: &Compiled, members: &[Member], g: &LengthGroup, to: &str) -> Option<f64> {
    let r = g.reference.as_deref()?;
    let _ = c.group(r)?;
    members.iter().filter(|m| m.group == r && m.to_ref.as_deref() == Some(to)).filter_map(|m| m.length).min_by(|a, b| a.total_cmp(b))
}

/// Verdicts of every group.
pub fn evaluate(c: &Compiled, members: &[Member]) -> Vec<GroupReport> {
    let mut out = vec![];
    for cg in &c.groups {
        let g = &cg.g;
        let mine: Vec<&Member> = members.iter().filter(|m| m.group == g.name).collect();
        if mine.is_empty() {
            out.push(GroupReport { name: g.name.clone(), pass: true, skipped: true, members: vec![], rules: vec![] });
            continue;
        }
        let mut rules = vec![];
        let missing: Vec<String> = mine.iter().filter(|m| m.length.is_none()).map(|m| format!("{}{}", m.short(), m.to.as_ref().map(|t| format!("->{t}")).unwrap_or_else(|| " (no far end)".into()))).collect();
        let res = |rule: &str, to: Option<&str>, pass: bool, value: Option<f64>, limit: Option<f64>, detail: String| RuleResult { group: g.name.clone(), rule: rule.into(), to: to.map(|s| s.to_string()), pass, value, limit, detail };
        rules.push(res("routed", None, missing.is_empty(), Some(missing.len() as f64), Some(0.0),
            if missing.is_empty() { format!("{} members routed", mine.len()) } else { format!("not routed: {}", missing.join(", ")) }));
        let tos: BTreeSet<&str> = mine.iter().filter_map(|m| m.to_ref.as_deref()).collect();
        let open = !missing.is_empty();
        for to in tos {
            let ms: Vec<&Member> = mine.iter().copied().filter(|m| m.to_ref.as_deref() == Some(to) && m.length.is_some()).collect();
            if ms.is_empty() {
                continue;
            }
            let l = |m: &Member| m.length.unwrap_or(0.0);
            let lo = ms.iter().copied().min_by(|a, b| l(a).total_cmp(&l(b))).expect("nonempty");
            let hi = ms.iter().copied().max_by(|a, b| l(a).total_cmp(&l(b))).expect("nonempty");
            let gate = |ok: bool| ok && !open;
            let openmsg = if open { format!("; not routed: {}", missing.join(", ")) } else { String::new() };
            if let Some(mx) = g.max {
                rules.push(res("max", Some(to), gate(l(hi) <= mx + EPS), Some(l(hi)), Some(mx), format!("longest {} {}{openmsg}", hi.short(), mil(l(hi)))));
            }
            if let Some(mn) = g.min {
                rules.push(res("min", Some(to), gate(l(lo) >= mn - EPS), Some(l(lo)), Some(mn), format!("shortest {} {}{openmsg}", lo.short(), mil(l(lo)))));
            }
            if let Some(t) = g.match_ {
                let s = l(hi) - l(lo);
                rules.push(res("match", Some(to), gate(s <= t + EPS), Some(s), Some(t), format!("spread {} ({} {:.3} .. {} {:.3}){openmsg}", mil(s), lo.short(), l(lo), hi.short(), l(hi))));
            }
            if let Some(t) = g.pair_match {
                let nets: Vec<String> = ms.iter().map(|m| m.net.clone()).collect();
                let mut worst: Option<(f64, String)> = None;
                let mut pairs = 0;
                for m in &ms {
                    if let Some((mate, true)) = c.mate(&m.net, &nets) {
                        if let Some(o) = ms.iter().find(|x| &x.net == mate) {
                            pairs += 1;
                            let d = (l(m) - l(o)).abs();
                            if worst.as_ref().map(|w| d > w.0).unwrap_or(true) {
                                worst = Some((d, format!("{} {:.3} / {} {:.3}", m.short(), l(m), o.short(), l(o))));
                            }
                        }
                    }
                }
                match worst {
                    Some((d, w)) => rules.push(res("pair_match", Some(to), gate(d <= t + EPS), Some(d), Some(t), format!("{pairs} pairs, worst {w}: {}{openmsg}", mil(d)))),
                    None => rules.push(res("pair_match", Some(to), false, None, Some(t), "no complete differential pair in the group".into())),
                }
            }
            if g.ref_max.is_some() || g.ref_min.is_some() {
                match reference(c, members, g, to) {
                    None => {
                        for (k, v) in [("ref_max", g.ref_max), ("ref_min", g.ref_min)] {
                            if v.is_some() {
                                rules.push(res(k, Some(to), false, None, None, format!("no routed member of the reference group {:?} to {to}", g.reference.as_deref().unwrap_or(""))));
                            }
                        }
                    }
                    Some(r) => {
                        if let Some(dx) = g.ref_max {
                            rules.push(res("ref_max", Some(to), gate(l(hi) <= r + dx + EPS), Some(l(hi)), Some(r + dx), format!("longest {} {} vs {}(min) {:.3} + {:.3}{openmsg}", hi.short(), mil(l(hi)), g.reference.as_deref().unwrap_or(""), r, dx)));
                        }
                        if let Some(dn) = g.ref_min {
                            rules.push(res("ref_min", Some(to), gate(l(lo) >= r + dn - EPS), Some(l(lo)), Some(r + dn), format!("shortest {} {} vs {}(min) {:.3} {:+.3}{openmsg}", lo.short(), mil(l(lo)), g.reference.as_deref().unwrap_or(""), r, dn)));
                        }
                    }
                }
            }
            if let (Some(cre), Some(t)) = (&cg.clock, g.clock_match) {
                let clk: Vec<&&Member> = ms.iter().filter(|m| net_match(cre, &m.net)).collect();
                match clk.first() {
                    None => rules.push(res("clock_match", Some(to), false, None, Some(t), "no clock member routed".into())),
                    Some(k) => {
                        let lc = l(k);
                        let w = ms.iter().filter(|m| !net_match(cre, &m.net)).max_by(|a, b| (l(a) - lc).abs().total_cmp(&(l(b) - lc).abs()));
                        let (d, wn) = w.map(|m| (l(m) - lc, m.short().to_string())).unwrap_or((0.0, String::new()));
                        rules.push(res("clock_match", Some(to), gate(d.abs() <= t + EPS), Some(d.abs()), Some(t), format!("worst {wn} {:+.3} mm ({:+.1} mil) vs {} {:.3}{openmsg}", d, d / crate::length::MIL, k.short(), lc)));
                    }
                }
            }
        }
        let pass = rules.iter().all(|r| r.pass);
        out.push(GroupReport { name: g.name.clone(), pass, skipped: false, members: mine.into_iter().cloned().collect(), rules });
    }
    out
}

/// What the tuner should do to one member.
#[derive(Clone, Debug, Serialize)]
pub struct Target {
    pub group: String,
    pub net: String,
    pub to_ref: String,
    pub length: f64,
    /// tune to this length (mm); members already longer stay
    pub target: f64,
    /// target - length when positive
    pub need: f64,
    /// longer than its group allows (only shortening helps)
    pub excess: f64,
    /// differential-pair mate (P / N)
    pub mate: Option<String>,
}

/// Tuning targets from the rules: groups are only lengthened. Per far-end part, a reference group grows until
/// every group referring to it fits under it (`ref_max`), then each group's members are raised into the band
/// `[t, longest]` with `t = longest - (1 - band_margin) * match` (at least `ref_min` + margin above the reference),
/// pairs' short sides to their mate within `pair_match`, clock groups around their clock. Explicit `target`s win.
/// Groups outside `tuned` (and `no_tune` groups) keep their lengths: no target above them, and as a reference
/// their current shortest member counts.
pub fn targets(c: &Compiled, members: &[Member], tune: &TuneCfg, tuned: Option<&BTreeSet<String>>) -> (Vec<Target>, Vec<String>) {
    let bm = tune.band_margin.clamp(0.0, 0.9);
    let mut notes = vec![];
    let mut out: Vec<Target> = vec![];
    let tos: BTreeSet<String> = members.iter().filter_map(|m| m.to_ref.clone()).collect();
    for to in &tos {
        let ms = |gname: &str| -> Vec<&Member> { members.iter().filter(|m| m.group == gname && m.to_ref.as_deref() == Some(to.as_str()) && m.length.is_some()).collect() };
        let lmax = |gname: &str| ms(gname).iter().filter_map(|m| m.length).fold(f64::NEG_INFINITY, f64::max);
        let lmin = |gname: &str| ms(gname).iter().filter_map(|m| m.length).fold(f64::INFINITY, f64::min);
        // order: groups that are references first (a reference of a reference before it)
        let mut order: Vec<&CGroup> = vec![];
        let mut left: Vec<&CGroup> = c.groups.iter().collect();
        while !left.is_empty() {
            let before = left.len();
            let mut i = 0;
            while i < left.len() {
                let ready = left[i].g.reference.as_ref().map(|r| order.iter().any(|o| &o.g.name == r)).unwrap_or(true);
                if ready {
                    order.push(left.remove(i));
                } else {
                    i += 1;
                }
            }
            if left.len() == before {
                notes.push(format!("reference cycle among {:?}", left.iter().map(|g| &g.g.name).collect::<Vec<_>>()));
                order.append(&mut left);
            }
        }
        let mut tgt: BTreeMap<String, f64> = BTreeMap::new();
        let mut rlen: BTreeMap<String, f64> = BTreeMap::new(); // reference length after tuning, per group
        for cg in order {
            let g = &cg.g;
            let gm = ms(&g.name);
            if gm.is_empty() {
                continue;
            }
            let hi_l = lmax(&g.name);
            let tol = g.match_.unwrap_or(0.0);
            let mrg = bm * g.match_.or(g.pair_match).unwrap_or(0.1);
            // what the groups that refer to this one need from it
            let mut need_ref = f64::NEG_INFINITY;
            for d in c.groups.iter().filter(|d| d.g.reference.as_deref() == Some(g.name.as_str())) {
                if let Some(dx) = d.g.ref_max {
                    let dl = lmax(&d.g.name);
                    if dl.is_finite() {
                        let dm = bm * d.g.match_.unwrap_or(0.1);
                        need_ref = need_ref.max(dl - dx + dm);
                    }
                }
            }
            let frozen = g.no_tune || tuned.map(|s| !s.contains(&g.name)).unwrap_or(false);
            let mut t = match g.target {
                _ if frozen => f64::NEG_INFINITY,
                Some(t) => t,
                None => {
                    let mut t = if g.match_.is_some() { hi_l - (1.0 - bm) * tol } else { lmin(&g.name) };
                    if need_ref.is_finite() {
                        // every member of a reference group is a candidate for "the shortest": all go up to it
                        t = t.max(need_ref);
                    }
                    if let Some(r) = g.reference.as_ref().and_then(|r| rlen.get(r)) {
                        if let Some(dn) = g.ref_min {
                            t = t.max(r + dn + mrg);
                        }
                        if let Some(dx) = g.ref_max {
                            if hi_l > r + dx + EPS {
                                notes.push(format!("{} to {to}: longest member {:.3} above the reference {:.3} + {:.3}: needs shortening or a longer reference", g.name, hi_l, r, dx));
                            }
                        }
                    }
                    if let (Some(_), Some(cm)) = (&cg.clock, g.clock_match) {
                        // around the clock: the clock is raised to (longest - band), the rest to (clock - band)
                        let cre = cg.clock.as_ref().expect("checked");
                        let lc = gm.iter().filter(|m| net_match(cre, &m.net)).filter_map(|m| m.length).fold(f64::NEG_INFINITY, f64::max);
                        if lc.is_finite() {
                            let tc = lc.max(hi_l - (1.0 - bm) * cm);
                            tgt.insert(format!("clock:{}", g.name), tc);
                            t = tc - (1.0 - bm) * cm;
                        }
                    }
                    t
                }
            };
            if let Some(mx) = g.max.filter(|_| !frozen) {
                if t > mx {
                    notes.push(format!("{} to {to}: target {t:.3} above max {mx:.3}; capped", g.name));
                    t = mx;
                }
            }
            tgt.insert(g.name.clone(), t);
            // reference length after tuning: the shortest member raised to t
            let after = gm.iter().filter_map(|m| m.length).map(|l| l.max(t)).fold(f64::INFINITY, f64::min);
            rlen.insert(g.name.clone(), after);
            let nets: Vec<String> = gm.iter().map(|m| m.net.clone()).collect();
            let clock_t = tgt.get(&format!("clock:{}", g.name)).copied();
            for m in &gm {
                let l = m.length.unwrap_or(0.0);
                let mut mt = t;
                if frozen {
                    out.push(Target { group: g.name.clone(), net: m.net.clone(), to_ref: to.clone(), length: l, target: l, need: 0.0, excess: 0.0, mate: None });
                    continue;
                }
                if let (Some(cre), Some(tc)) = (&cg.clock, clock_t) {
                    if net_match(cre, &m.net) {
                        mt = tc;
                    }
                }
                let mate = c.mate(&m.net, &nets).map(|(x, _)| x.clone());
                if let (Some(pm), Some(mn)) = (g.pair_match, mate.as_ref()) {
                    if let Some(ol) = gm.iter().find(|x| &x.net == mn).and_then(|x| x.length) {
                        // the mate is longer than the target: follow it within the pair tolerance (exactly, for a
                        // reference group whose members all count as the reference)
                        let follow = if need_ref.is_finite() { ol } else { ol - (1.0 - bm) * pm };
                        mt = mt.max(follow.min(ol));
                    }
                }
                let mut excess = 0.0;
                if let Some(mx) = g.max {
                    excess = f64::max(excess, l - mx);
                }
                if let (Some(dx), Some(r)) = (g.ref_max, g.reference.as_ref().and_then(|r| rlen.get(r))) {
                    excess = excess.max(l - (r + dx));
                }
                out.push(Target { group: g.name.clone(), net: m.net.clone(), to_ref: to.clone(), length: l, target: mt, need: (mt - l).max(0.0), excess: excess.max(0.0), mate });
            }
        }
    }
    (out, notes)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::Config;

    fn mem(g: &str, net: &str, l: f64) -> Member {
        Member { group: g.into(), net: net.into(), from: "U1.1".into(), to: Some("U2.1".into()), to_ref: Some("U2".into()), length: Some(l), barrel: 0.0, stub: 0.0, series: vec![], segs: vec![], entry: None }
    }

    fn ddr() -> Compiled {
        let t = "[length]\nunit = 'mil'\n\
                 [[length.group]]\nname = 'clk'\nnets = 'CLK_[PN]'\nmax = 2250\nmatch = 5\npair_match = 5\n\
                 [[length.group]]\nname = 'addr'\nnets = 'A\\d+'\nref = 'clk'\nref_max = 0\nref_min = -200\nmatch = 25\n\
                 [[length.group]]\nname = 'lane0'\nnets = ['D[0-7]', 'DQS0_[PN]']\nref = 'clk'\nref_max = 0\nmatch = 25\npair_match = 10\n";
        let c = Config::parse(t).unwrap();
        Compiled::new(&c.length).unwrap()
    }

    #[test]
    fn verdicts_like_table_3_3() {
        let c = ddr();
        let ms = vec![
            mem("clk", "CLK_P", 20.0), mem("clk", "CLK_N", 19.0),
            mem("addr", "A0", 19.5), mem("addr", "A1", 18.0),
            mem("lane0", "D0", 10.0), mem("lane0", "DQS0_P", 10.1), mem("lane0", "DQS0_N", 10.4),
        ];
        let r = evaluate(&c, &ms);
        let get = |g: &str, rule: &str| r.iter().find(|x| x.name == g).unwrap().rules.iter().find(|x| x.rule == rule).unwrap().clone();
        assert!(get("clk", "max").pass);
        assert!(!get("clk", "pair_match").pass, "1 mm > 5 mil");
        assert!((get("clk", "pair_match").value.unwrap() - 1.0).abs() < 1e-12);
        assert!(!get("addr", "ref_max").pass, "19.5 > clk min 19");
        assert!((get("addr", "ref_max").limit.unwrap() - 19.0).abs() < 1e-12);
        assert!(!get("addr", "match").pass, "1.5 mm > 25 mil");
        assert!(get("addr", "ref_min").pass, "18 >= 19 - 5.08");
        assert!(!get("lane0", "pair_match").pass, "0.3 mm > 10 mil");
        assert!(get("lane0", "routed").pass);
    }

    #[test]
    fn targets_grow_the_clock_over_its_dependents() {
        let c = ddr();
        let ms = vec![mem("clk", "CLK_P", 20.0), mem("clk", "CLK_N", 19.0), mem("addr", "A0", 21.0), mem("addr", "A1", 18.0)];
        let (t, notes) = targets(&c, &ms, &TuneCfg::default(), None);
        assert!(notes.is_empty(), "{notes:?}");
        let get = |n: &str| t.iter().find(|x| x.net == n).unwrap().clone();
        let clk = get("CLK_N").target;
        assert_eq!(clk, get("CLK_P").target, "the pair goes to one target");
        assert!(clk >= 21.0, "clock(min) >= the longest address member: {clk}");
        let a1 = get("A1");
        assert!(a1.target >= 21.0 - 0.635 && a1.target <= 21.0 && a1.need > 0.0, "{a1:?}");
        assert_eq!(get("A0").need, 0.0);
        // after tuning to the targets every rule passes
        let tuned: Vec<Member> = ms.iter().map(|m| { let mut m = m.clone(); m.length = Some(m.length.unwrap().max(get(&m.net).target)); m }).collect();
        for g in evaluate(&c, &tuned) {
            assert!(g.pass, "{:?}", g.rules);
        }
    }

    #[test]
    fn pair_mate_and_natkey() {
        let c = ddr();
        let nets = vec!["X/DQS0_P".to_string(), "X/DQS0_N".to_string(), "X/D1".to_string()];
        assert_eq!(c.mate("X/DQS0_P", &nets), Some((&nets[1], true)));
        assert_eq!(c.mate("X/DQS0_N", &nets), Some((&nets[0], false)));
        assert_eq!(c.mate("X/D1", &nets), None);
        let mut v = vec!["D10", "D9", "A1"];
        v.sort_by_key(|s| natkey(s));
        assert_eq!(v, ["A1", "D9", "D10"]);
    }
}
