//! Critical loops: the connections of a board whose length (and enclosed area) costs far more than ordinary
//! wirelength (`kopt check BOARD loops`; a strongly weighted cost term of the placement stages).
//!
//! Detected from the netlist and the parts' reference, value and footprint name (and the schematic pin names,
//! when the board has them). Nothing is board-specific; every pattern below is a `[loops]` key.
//!
//! **1. Connector protection** (`connector`). On a net of a connector pin (not ground, at most `max_net_pads`
//! pads): a TVS / ESD diode or array (`tvs`), a diode to ground or a rail (`diode`: a clamp, or a series
//! reverse-polarity diode), a ferrite, fuse or common-mode choke, or a resistor in series to a signal net
//! (`series`) must sit at that pin, before whatever it protects. Behind a series element or diode, a TVS on its
//! far net belongs to the same protection (`tvs-2`) and must sit at that element.
//!
//! **2. Switching converters** (`converter`). A converter is an IC pad on a switch node: a net with an inductor
//! and at least one more sign (a `SW` / `PH` / `LX` pin or net name, a catch diode to ground, a diode to an
//! output, or a bootstrap capacitor back to the IC). Its loops: the hot loop (input capacitor, IC input pin,
//! switch pin, catch diode or the IC's ground, back to the capacitor; for a boost: switch, diode, output
//! capacitor, ground), switch node to inductor (`switch-inductor`), the bootstrap capacitor (`bootstrap`), the
//! output capacitors (`output`), further input capacitors (`input-cap`) and the feedback divider at the feedback
//! pin (`feedback`), which also keeps `fb_keepaway` from the switch node.
//!
//! **3. Bypass capacitors** (`bypass`). A capacitor between a power net and ground, below `bulk_min_uf`, on a net
//! with an IC pin, serves one IC power pin: capacitors are taken smallest value first, each to its nearest pin
//! that has none yet (then a second round), within `bypass_reach`. The loop is capacitor pad, IC power pin, the
//! IC's nearest ground pin, capacitor ground pad. A bulk capacitor, a capacitor on a net without an IC pin, and
//! one further than `bypass_reach` from every pin are not bypass capacitors (listed as `skipped`).
//!
//! **4. Declared loops** (`user`): `[[loops.loop]]` with `nodes = ["U3.12", "C40.1", "C40.2", "U3.13"]`
//! (`REF.PAD`, or `REF` for the part's origin).
//!
//! **Cost.** A loop is a chain of nodes (pads). Its length is the sum of the distances between consecutive nodes
//! (closed loops: back to the first), its area the polygon's. Cost = `weight x (length + area_weight x area)` plus
//! `weight x max(0, keepaway - distance)^2` for each keep-away pair.

use regex::Regex;
use serde::Serialize;
use serde_json::{json, Value};
use std::collections::{BTreeMap, BTreeSet};

use crate::config::{net_match, rx, Config};
use crate::geom::{dist, poly_area, P};
use crate::model::{Footprint, Model};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "kebab-case")]
pub enum Class {
    Connector,
    Converter,
    Bypass,
    User,
}

impl Class {
    pub fn name(&self) -> &'static str {
        match self {
            Class::Connector => "connector",
            Class::Converter => "converter",
            Class::Bypass => "bypass",
            Class::User => "user",
        }
    }
}

/// A point of a loop: a pad of a footprint (or its origin), by index into the model's footprints.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Node {
    #[serde(skip)]
    pub fp: usize,
    #[serde(skip)]
    pub pad: Option<usize>,
    /// `REF.PAD` (`REF` for the origin)
    pub label: String,
}

/// Node `node` of the loop must stay `min` mm from another pad.
#[derive(Clone, Debug, PartialEq)]
pub struct Repel {
    pub node: usize,
    pub from: Node,
    pub min: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Loop {
    pub class: Class,
    pub kind: &'static str,
    pub name: String,
    pub nodes: Vec<Node>,
    pub closed: bool,
    pub weight: f64,
    pub repel: Vec<Repel>,
    /// the pads a protection part should be nearer to the connector than (connector loops: `order_ok`)
    pub behind: Vec<Node>,
}

/// What the detection found.
#[derive(Clone, Debug, Default)]
pub struct Detected {
    pub loops: Vec<Loop>,
    /// candidates that are not loops, with the reason (`C12: bulk (100 uF)`)
    pub skipped: Vec<String>,
}

/// `[[loops.loop]]`: a declared loop.
#[derive(Clone, Debug, Default, PartialEq, serde::Deserialize, Serialize, schemars::JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct UserLoop {
    pub name: String,
    /// `REF.PAD` (a pad) or `REF` (the part's origin), in loop order; at least two
    pub nodes: Vec<String>,
    /// cost weight (default: `converter_weight`)
    pub weight: Option<f64>,
    /// the last node connects back to the first (default: true with three or more nodes)
    pub closed: Option<bool>,
}

pub const DEFAULT_GROUND: &str = r"(?i)(A|D|P|S|C|E)?GND\w*|VSS\w*|0V|EARTH|GROUND";
pub const DEFAULT_POWER: &str = r"(?i)\+?\d+V\d*\w*|\+\w+|\w*V(CC|DD|IN|BUS|BAT|SYS|PP|IO|REF)\w*|\w*(3V3|5V0?|1V8|1V2|1V1|1V0|2V5|12V|24V|48V)\w*|PWR\w*|P\d+V\w*";
pub const DEFAULT_TVS: &str = r"(?i).*(tvs|esd|smbj|smaj|smcj|smf\d|p6ke|p4sm|sm712|pesd|prtr|usblc|sp05|srv05|tpd\d|rclamp|cdsot|nup\d|lesd|pgb1|sd05).*";

/// Parameters of the detection (`[loops]` over the defaults).
#[derive(Clone, Debug)]
pub struct LoopParams {
    pub detect: bool,
    pub connector_weight: f64,
    pub bypass_weight: f64,
    pub converter_weight: f64,
    pub area_weight: f64,
    pub ground: Regex,
    pub power: Regex,
    pub connectors: Regex,
    pub tvs: Regex,
    pub ignore: Option<Regex>,
    pub bulk_min_uf: f64,
    pub bypass_reach: f64,
    pub fb_keepaway: f64,
    pub max_net_pads: usize,
    pub user: Vec<UserLoop>,
}

impl LoopParams {
    pub fn new(cfg: &Config) -> anyhow::Result<LoopParams> {
        let c = &cfg.loops;
        let pat = |o: &Option<String>, d: &str| rx(o.as_deref().unwrap_or(d));
        let p = LoopParams {
            detect: c.detect.unwrap_or(true),
            connector_weight: c.connector_weight.unwrap_or(4.0),
            bypass_weight: c.bypass_weight.unwrap_or(3.0),
            converter_weight: c.converter_weight.unwrap_or(6.0),
            area_weight: c.area_weight.unwrap_or(0.25),
            ground: pat(&c.ground, DEFAULT_GROUND)?,
            power: pat(&c.power, DEFAULT_POWER)?,
            connectors: pat(&c.connectors, super::perimeter::DEFAULT_CONNECTORS)?,
            tvs: pat(&c.tvs, DEFAULT_TVS)?,
            ignore: c.ignore.as_deref().map(rx).transpose()?,
            bulk_min_uf: c.bulk_min_uf.unwrap_or(10.0),
            bypass_reach: c.bypass_reach.unwrap_or(25.0),
            fb_keepaway: c.fb_keepaway.unwrap_or(3.0),
            max_net_pads: c.max_net_pads.unwrap_or(24),
            user: c.loops.clone(),
        };
        for (k, v) in [("connector_weight", p.connector_weight), ("bypass_weight", p.bypass_weight), ("converter_weight", p.converter_weight), ("area_weight", p.area_weight)] {
            anyhow::ensure!(v.is_finite() && (0.0..=1000.0).contains(&v), "[loops] {k} = {v}: 0 to 1000");
        }
        anyhow::ensure!(p.bulk_min_uf.is_finite() && p.bulk_min_uf > 0.0, "[loops] bulk_min_uf = {}: above 0", p.bulk_min_uf);
        anyhow::ensure!(p.bypass_reach.is_finite() && p.bypass_reach > 0.0, "[loops] bypass_reach = {}: above 0 mm", p.bypass_reach);
        anyhow::ensure!(p.fb_keepaway.is_finite() && (0.0..=50.0).contains(&p.fb_keepaway), "[loops] fb_keepaway = {}: 0 to 50 mm", p.fb_keepaway);
        anyhow::ensure!(p.max_net_pads >= 2, "[loops] max_net_pads = {}: at least 2", p.max_net_pads);
        for (i, u) in p.user.iter().enumerate() {
            anyhow::ensure!(u.nodes.len() >= 2, "[[loops.loop]] {} ({:?}): at least two nodes", i + 1, u.name);
            anyhow::ensure!(u.weight.map(|w| w.is_finite() && (0.0..=1000.0).contains(&w)).unwrap_or(true), "[[loops.loop]] {} ({:?}): weight 0 to 1000", i + 1, u.name);
        }
        Ok(p)
    }
}

// ------------------------------------------------------------------------------------------------ parts

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PartKind {
    Cap,
    Res,
    Inductor,
    Ferrite,
    Fuse,
    Choke,
    Diode,
    Tvs,
    EsdArray,
    Connector,
    Ic,
    Other,
}

/// The letters a reference starts with, upper case (`C12` -> `C`, `FB3` -> `FB`).
pub fn prefix(reference: &str) -> String {
    reference.chars().take_while(|c| c.is_ascii_alphabetic()).collect::<String>().to_ascii_uppercase()
}

/// (prefix, number) for a natural ordering of references (`C2` before `C10`).
fn ref_key(reference: &str) -> (String, u64, String) {
    let p = prefix(reference);
    let n = reference[p.len()..].chars().take_while(|c| c.is_ascii_digit()).collect::<String>().parse().unwrap_or(u64::MAX);
    (p, n, reference.to_string())
}

struct Pats {
    led: Regex,
    ferrite: Regex,
    choke: Regex,
    conn_lib: Regex,
    sw_pin: Regex,
    sw_net: Regex,
    vin_pin: Regex,
    fb_pin: Regex,
    pwr_pin: Regex,
    cap: Regex,
}

fn pats() -> &'static Pats {
    static P: std::sync::OnceLock<Pats> = std::sync::OnceLock::new();
    P.get_or_init(|| {
        let r = |s: &str| Regex::new(s).expect("built-in pattern");
        Pats {
            led: r(r"(?i)(^|[^a-z])led([^a-z]|$)"),
            ferrite: r(r"(?i)ferrite|bead|blm\d|mmz\d|mpz\d|bkp?\d|@\s*\d+\s*mhz|^\s*\d+(\.\d+)?\s*(r|ohm|Ω)(\s|@|$)"),
            choke: r(r"(?i)cmc|common.?mode|acm\d|dlw\d|choke"),
            conn_lib: r(r"(?i)^connector|usb_[abc]_|rj45|terminalblock|pinheader|pinsocket|din41612|jst_|molex_"),
            sw_pin: r(r"(?i)^(sw\d*|ph\d*|lx\d*|phase\d*|vsw|swn)$"),
            sw_net: r(r"(?i)(^|[_/.\-])(sw|ph|lx|phase|switch)([_.\-]|\d|$)"),
            vin_pin: r(r"(?i)^(p?vin\d*|in|vcc|pvdd|vdd|avin|vs|vbat)$"),
            fb_pin: r(r"(?i)^(fb\d*|vfb|vsense|vsns|adj|sense|vos)$"),
            pwr_pin: r(r"(?i)^(a|d|p)?v(dd|cc|in|bat|ref)\w*$"),
            cap: r(r"(?i)^\s*(\d+)(?:[.,](\d+))?\s*(p|n|u|µ|μ|m)?(f)?(\d+)?"),
        }
    })
}

/// A capacitor value in uF (`100n`, `0.1uF`, `4u7`, `22µF/10V`, `1000pF`); None when it does not parse.
pub fn cap_uf(value: &str) -> Option<f64> {
    let c = pats().cap.captures(value)?;
    let unit = c.get(3).map(|m| m.as_str().to_lowercase());
    // a bare number without a unit letter or an F is not a capacitance
    if unit.is_none() && c.get(4).is_none() {
        return None;
    }
    let mut digits = c[1].to_string();
    let frac = match (c.get(2), c.get(5)) {
        (Some(f), _) => f.as_str().to_string(),
        // 4u7: the digits after the unit letter are the fraction
        (None, Some(t)) if unit.is_some() && c.get(4).is_none() => t.as_str().to_string(),
        _ => String::new(),
    };
    if !frac.is_empty() {
        digits = format!("{digits}.{frac}");
    }
    let v: f64 = digits.parse().ok()?;
    let mul = match unit.as_deref() {
        Some("p") => 1e-6,
        Some("n") => 1e-3,
        Some("u") | Some("µ") | Some("μ") => 1.0,
        Some("m") => 1e3,
        _ => 1e6,
    };
    Some(v * mul)
}

/// What a footprint is, by reference prefix, value and footprint name.
pub fn kind_of(f: &Footprint, p: &LoopParams) -> PartKind {
    let pre = prefix(&f.reference);
    let name = super::perimeter::fp_name(&f.lib_id);
    let text = format!("{} {}", f.value, name);
    let ps = pats();
    let tvs = p.tvs.is_match(&f.value) || p.tvs.is_match(name);
    if p.connectors.is_match(&f.reference) || ps.conn_lib.is_match(&f.lib_id) || ps.conn_lib.is_match(name) {
        return PartKind::Connector;
    }
    match pre.as_str() {
        "C" => PartKind::Cap,
        "R" | "RN" => PartKind::Res,
        "FB" => PartKind::Ferrite,
        "F" => PartKind::Fuse,
        "L" if ps.choke.is_match(&text) => PartKind::Choke,
        "L" if ps.ferrite.is_match(&text) => PartKind::Ferrite,
        "L" => PartKind::Inductor,
        "D" | "TVS" | "Z" | "ZD" | "ESD" | "VD" => {
            if tvs {
                PartKind::Tvs
            } else if ps.led.is_match(&text) {
                PartKind::Other
            } else {
                PartKind::Diode
            }
        }
        "T" | "CMC" | "FL" | "LF" if ps.choke.is_match(&text) => PartKind::Choke,
        "U" | "IC" => {
            if tvs {
                PartKind::EsdArray
            } else {
                PartKind::Ic
            }
        }
        _ => PartKind::Other,
    }
}

// ------------------------------------------------------------------------------------------------ geometry

/// Where a node is on model `m`.
pub fn node_xy(m: &Model, n: &Node) -> P {
    let f = &m.footprints[n.fp];
    match n.pad {
        Some(i) => (f.pads[i].x, f.pads[i].y),
        None => (f.x, f.y),
    }
}

/// Length, area and cost of a loop.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize)]
pub struct Measure {
    pub length: f64,
    pub area: f64,
    pub cost: f64,
}

impl Loop {
    /// Length (mm), area (mm^2) and cost with the node positions of `pos`.
    pub fn measure(&self, pos: &dyn Fn(&Node) -> P, area_weight: f64) -> Measure {
        let pts: Vec<P> = self.nodes.iter().map(pos).collect();
        let mut length: f64 = pts.windows(2).map(|w| dist(w[0], w[1])).sum();
        let ring = self.closed && pts.len() >= 3;
        if ring {
            length += dist(pts[pts.len() - 1], pts[0]);
        }
        let area = if ring { poly_area(&pts) } else { 0.0 };
        let mut cost = self.weight * (length + area_weight * area);
        for r in &self.repel {
            let short = r.min - dist(pts[r.node], pos(&r.from));
            if short > 0.0 {
                cost += self.weight * short * short;
            }
        }
        Measure { length, area, cost }
    }

    /// The footprints of the loop (indices, sorted).
    pub fn fps(&self) -> Vec<usize> {
        let s: BTreeSet<usize> = self.nodes.iter().map(|n| n.fp).chain(self.repel.iter().map(|r| r.from.fp)).collect();
        s.into_iter().collect()
    }
}

// ------------------------------------------------------------------------------------------------ detection

struct Det<'a> {
    m: &'a Model,
    p: &'a LoopParams,
    kinds: Vec<PartKind>,
    /// net -> (footprint, pad)
    pads_of: BTreeMap<&'a str, Vec<(usize, usize)>>,
    zone_nets: BTreeSet<String>,
}

impl<'a> Det<'a> {
    fn node(&self, fp: usize, pad: usize) -> Node {
        let f = &self.m.footprints[fp];
        Node { fp, pad: Some(pad), label: format!("{}.{}", f.reference, f.pads[pad].num) }
    }

    fn xy(&self, fp: usize, pad: usize) -> P {
        let p = &self.m.footprints[fp].pads[pad];
        (p.x, p.y)
    }

    fn ground(&self, net: &str) -> bool {
        !net.is_empty() && net_match(&self.p.ground, net)
    }

    fn power(&self, net: &str) -> bool {
        if net.is_empty() || self.ground(net) {
            return false;
        }
        net_match(&self.p.power, net)
            || self.zone_nets.contains(net)
            || self.pads_of.get(net).map(|v| v.iter().any(|&(f, i)| {
                let pd = &self.m.footprints[f].pads[i];
                pd.pintype == "power_in" || pats().pwr_pin.is_match(&pd.pinfunction)
            })).unwrap_or(false)
    }

    /// the first pad of footprint `fp` on `net`
    fn pad_on(&self, fp: usize, net: &str) -> Option<usize> {
        self.m.footprints[fp].pads.iter().position(|p| p.net == net)
    }

    /// the pad of `fp` on `net` nearest to `to`
    fn pad_near(&self, fp: usize, net: &str, to: P) -> Option<usize> {
        let f = &self.m.footprints[fp];
        (0..f.pads.len()).filter(|&i| f.pads[i].net == net).min_by(|&a, &b| dist((f.pads[a].x, f.pads[a].y), to).total_cmp(&dist((f.pads[b].x, f.pads[b].y), to)).then(a.cmp(&b)))
    }

    /// the nets of a part other than `net` (sorted, no empty ones)
    fn other_nets(&self, fp: usize, net: &str) -> Vec<&'a str> {
        let s: BTreeSet<&str> = self.m.footprints[fp].pads.iter().map(|p| p.net.as_str()).filter(|n| !n.is_empty() && *n != net).collect();
        s.into_iter().collect()
    }

    /// footprints of `kind` with a pad on `net` (by reference order)
    fn parts_on(&self, net: &str, kinds: &[PartKind]) -> Vec<usize> {
        let s: BTreeSet<usize> = self.pads_of.get(net).into_iter().flatten().map(|x| x.0).filter(|&f| kinds.contains(&self.kinds[f]) && !self.ignored(f)).collect();
        let mut v: Vec<usize> = s.into_iter().collect();
        v.sort_by_key(|&f| ref_key(&self.m.footprints[f].reference));
        v
    }

    fn ignored(&self, fp: usize) -> bool {
        self.p.ignore.as_ref().map(|r| r.is_match(&self.m.footprints[fp].reference)).unwrap_or(false)
    }

    fn net_size(&self, net: &str) -> usize {
        self.pads_of.get(net).map(|v| v.len()).unwrap_or(0)
    }

    /// capacitors between `net` and a ground net: (footprint, pad on net, pad on ground)
    fn caps_to_ground(&self, net: &str) -> Vec<(usize, usize, usize)> {
        let mut v = vec![];
        for c in self.parts_on(net, &[PartKind::Cap]) {
            let others = self.other_nets(c, net);
            if others.len() == 1 && self.ground(others[0]) {
                if let (Some(a), Some(g)) = (self.pad_on(c, net), self.pad_on(c, others[0])) {
                    v.push((c, a, g));
                }
            }
        }
        v
    }

    fn connector_loops(&self, out: &mut Vec<Loop>) {
        let shunt = [PartKind::Tvs, PartKind::EsdArray];
        let mut seen: BTreeSet<(usize, usize, String)> = BTreeSet::new();
        for (ji, j) in self.m.footprints.iter().enumerate() {
            if self.kinds[ji] != PartKind::Connector || self.ignored(ji) {
                continue;
            }
            let nets: BTreeSet<&str> = j.pads.iter().map(|p| p.net.as_str()).filter(|n| !n.is_empty() && !self.ground(n)).collect();
            for net in nets {
                if self.net_size(net) > self.p.max_net_pads {
                    continue;
                }
                // what the protection stands in front of: pads of the net on parts that are neither connectors nor
                // protection themselves
                let behind: Vec<Node> = self
                    .pads_of[net]
                    .iter()
                    .filter(|&&(f, _)| matches!(self.kinds[f], PartKind::Ic | PartKind::Other | PartKind::Cap | PartKind::Inductor))
                    .map(|&(f, i)| self.node(f, i))
                    .collect();
                let fps: BTreeSet<usize> = self.pads_of[net].iter().map(|x| x.0).filter(|&f| f != ji && !self.ignored(f)).collect();
                let mut fps: Vec<usize> = fps.into_iter().collect();
                fps.sort_by_key(|&f| ref_key(&self.m.footprints[f].reference));
                for f in fps {
                    let Some(pp) = self.pad_on(f, net) else { continue };
                    let others = self.other_nets(f, net);
                    let rail = |n: &&str| self.ground(n) || self.power(n);
                    let kind = match self.kinds[f] {
                        PartKind::Tvs | PartKind::EsdArray => "tvs",
                        PartKind::Diode if others.len() == 1 && rail(&others[0]) => "diode",
                        PartKind::Ferrite | PartKind::Fuse | PartKind::Choke if !others.is_empty() => "series",
                        PartKind::Res if others.len() == 1 && !rail(&others[0]) && self.net_size(net) <= 4 => "series",
                        _ => continue,
                    };
                    let Some(jp) = self.pad_near(ji, net, self.xy(f, pp)) else { continue };
                    if !seen.insert((ji, f, net.to_string())) {
                        continue;
                    }
                    let pr = &self.m.footprints[f].reference;
                    out.push(Loop {
                        class: Class::Connector,
                        kind,
                        name: format!("{}.{} {} {} ({})", j.reference, j.pads[jp].num, kind, pr, net),
                        nodes: vec![self.node(ji, jp), self.node(f, pp)],
                        closed: false,
                        weight: self.p.connector_weight,
                        repel: vec![],
                        behind: if kind == "series" { vec![] } else { behind.clone() },
                    });
                    // behind a series element or diode: a TVS on its far net belongs to the same protection
                    if kind == "series" || kind == "diode" {
                        for far in others.iter().filter(|n| !self.ground(n) && self.net_size(n) <= self.p.max_net_pads) {
                            let Some(sp) = self.pad_on(f, far) else { continue };
                            for t in self.parts_on(far, &shunt) {
                                let Some(tp) = self.pad_near(t, far, self.xy(f, sp)) else { continue };
                                if t == f || !seen.insert((f, t, far.to_string())) {
                                    continue;
                                }
                                out.push(Loop {
                                    class: Class::Connector,
                                    kind: "tvs-2",
                                    name: format!("{}.{} tvs-2 {} ({})", pr, self.m.footprints[f].pads[sp].num, self.m.footprints[t].reference, far),
                                    nodes: vec![self.node(f, sp), self.node(t, tp)],
                                    closed: false,
                                    weight: self.p.connector_weight,
                                    repel: vec![],
                                    behind: vec![],
                                });
                            }
                        }
                    }
                }
            }
        }
    }

    /// The converters and their loops; the capacitors they use go into `used`.
    fn converter_loops(&self, out: &mut Vec<Loop>, used: &mut BTreeSet<usize>) {
        let ps = pats();
        let w = self.p.converter_weight;
        for (ui, u) in self.m.footprints.iter().enumerate() {
            if self.kinds[ui] != PartKind::Ic || self.ignored(ui) {
                continue;
            }
            let mut done: BTreeSet<&str> = BTreeSet::new();
            for (si, spad) in u.pads.iter().enumerate() {
                let s = spad.net.as_str();
                if s.is_empty() || self.ground(s) || !done.insert(s) || self.net_size(s) > 12 {
                    continue;
                }
                // the inductor: a two-net inductor on the switch node
                let Some((l, lo)) = self.parts_on(s, &[PartKind::Inductor]).into_iter().find_map(|l| {
                    let o = self.other_nets(l, s);
                    (o.len() == 1).then(|| (l, o[0]))
                }) else {
                    continue;
                };
                let diodes: Vec<(usize, &str)> = self.parts_on(s, &[PartKind::Diode]).into_iter().filter_map(|d| {
                    let o = self.other_nets(d, s);
                    (o.len() == 1).then(|| (d, o[0]))
                }).collect();
                let catch = diodes.iter().find(|(_, o)| self.ground(o)).copied();
                let boost_d = diodes.iter().find(|(_, o)| !self.ground(o) && *o != lo && !self.caps_to_ground(o).is_empty()).copied();
                let boots: Vec<(usize, &str)> = self
                    .parts_on(s, &[PartKind::Cap])
                    .into_iter()
                    .filter_map(|c| {
                        let o = self.other_nets(c, s);
                        (o.len() == 1 && !self.ground(o[0]) && self.net_size(o[0]) <= 4 && self.pad_on(ui, o[0]).is_some()).then(|| (c, o[0]))
                    })
                    .collect();
                let named = ps.sw_pin.is_match(&spad.pinfunction) || ps.sw_net.is_match(crate::config::short_net(s));
                if !(named || catch.is_some() || boost_d.is_some() || !boots.is_empty()) {
                    continue;
                }
                let uref = &u.reference;
                let s_xy = self.xy(ui, si);
                let Some(ls) = self.pad_near(l, s, s_xy) else { continue };
                let lref = &self.m.footprints[l].reference;
                let lp = |name: String, kind: &'static str, nodes: Vec<Node>, closed: bool, weight: f64| Loop { class: Class::Converter, kind, name, nodes, closed, weight, repel: vec![], behind: vec![] };
                out.push(lp(format!("{uref} switch-inductor {lref} ({s})"), "switch-inductor", vec![self.node(ui, si), self.node(l, ls)], false, w));
                for &(c, bn) in &boots {
                    if let (Some(ub), Some(cb), Some(cs)) = (self.pad_on(ui, bn), self.pad_on(c, bn), self.pad_on(c, s)) {
                        used.insert(c);
                        out.push(lp(format!("{uref} bootstrap {} ({bn})", self.m.footprints[c].reference), "bootstrap", vec![self.node(ui, ub), self.node(c, cb), self.node(c, cs), self.node(ui, si)], true, w));
                    }
                }
                // the IC's ground pad nearest to a point
                let u_gnd = |to: P| -> Option<usize> { (0..u.pads.len()).filter(|&i| self.ground(&u.pads[i].net)).min_by(|&a, &b| dist(self.xy(ui, a), to).total_cmp(&dist(self.xy(ui, b), to)).then(a.cmp(&b))) };
                let boot_nets: BTreeSet<&str> = boots.iter().map(|b| b.1).collect();
                let (out_net, in_net): (&str, Option<&str>) = match boost_d {
                    Some((_, x)) => (x, Some(lo)),
                    None => {
                        // buck: the input is the IC's VIN pin, else its net with the most capacitors to ground
                        let cand = |n: &str| !n.is_empty() && n != s && n != lo && !self.ground(n) && !boot_nets.contains(n);
                        let by_pin = u.pads.iter().find(|p| ps.vin_pin.is_match(&p.pinfunction) && cand(&p.net)).map(|p| p.net.as_str());
                        let by_caps = || {
                            let nets: BTreeSet<&str> = u.pads.iter().map(|p| p.net.as_str()).filter(|n| cand(n) && !self.caps_to_ground(n).is_empty()).collect();
                            nets.into_iter().max_by(|a, b| self.power(a).cmp(&self.power(b)).then(self.caps_to_ground(a).len().cmp(&self.caps_to_ground(b).len())).then(b.cmp(a)))
                        };
                        (lo, by_pin.or_else(by_caps))
                    }
                };
                // nearest capacitors to ground of a net, by distance of their pad to a point
                let nearest_caps = |net: &str, to: P, n: usize| -> Vec<(usize, usize, usize)> {
                    let mut v = self.caps_to_ground(net);
                    v.sort_by(|a, b| dist(self.xy(a.0, a.1), to).total_cmp(&dist(self.xy(b.0, b.1), to)).then(ref_key(&self.m.footprints[a.0].reference).cmp(&ref_key(&self.m.footprints[b.0].reference))));
                    v.truncate(n);
                    v
                };
                if let Some((bd, x)) = boost_d {
                    // boost hot loop: switch, diode, output capacitor, ground
                    if let (Some(ds), Some(dx)) = (self.pad_on(bd, s), self.pad_on(bd, x)) {
                        for (k, &(c, cv, cg)) in nearest_caps(x, self.xy(bd, dx), 2).iter().enumerate() {
                            used.insert(c);
                            let mut nodes = vec![self.node(ui, si), self.node(bd, ds), self.node(bd, dx), self.node(c, cv), self.node(c, cg)];
                            if let Some(g) = u_gnd(self.xy(c, cg)) {
                                nodes.push(self.node(ui, g));
                            }
                            out.push(lp(format!("{uref} {} {} ({x})", if k == 0 { "hot-loop" } else { "output" }, self.m.footprints[c].reference), if k == 0 { "hot-loop" } else { "output" }, nodes, true, if k == 0 { w } else { w * 0.5 }));
                        }
                    }
                    if let Some(lin) = self.pad_on(l, lo) {
                        for &(c, cv, _) in &nearest_caps(lo, self.xy(l, lin), 1) {
                            used.insert(c);
                            out.push(lp(format!("{uref} input-cap {} ({lo})", self.m.footprints[c].reference), "input-cap", vec![self.node(c, cv), self.node(l, lin)], false, w * 0.5));
                        }
                    }
                } else {
                    if let Some(vin) = in_net {
                        if let Some(uv) = self.pad_near(ui, vin, s_xy) {
                            for (k, &(c, cv, cg)) in nearest_caps(vin, self.xy(ui, uv), 3).iter().enumerate() {
                                used.insert(c);
                                let cref = &self.m.footprints[c].reference;
                                if k > 0 {
                                    out.push(lp(format!("{uref} input-cap {cref} ({vin})"), "input-cap", vec![self.node(c, cv), self.node(ui, uv)], false, w * 0.5));
                                    continue;
                                }
                                let mut nodes = vec![self.node(c, cv), self.node(ui, uv)];
                                match catch {
                                    Some((d, g)) => {
                                        if let (Some(ds), Some(dg)) = (self.pad_on(d, s), self.pad_on(d, g)) {
                                            nodes.extend([self.node(ui, si), self.node(d, ds), self.node(d, dg)]);
                                        }
                                    }
                                    None => {
                                        if let Some(g) = u_gnd(self.xy(c, cg)) {
                                            nodes.push(self.node(ui, g));
                                        }
                                    }
                                }
                                nodes.push(self.node(c, cg));
                                out.push(lp(format!("{uref} hot-loop {cref} ({vin})"), "hot-loop", nodes, true, w));
                            }
                        }
                    }
                    if let Some(lop) = self.pad_on(l, out_net) {
                        for &(c, cv, cg) in &nearest_caps(out_net, self.xy(l, lop), 2) {
                            used.insert(c);
                            let mut nodes = vec![self.node(l, lop), self.node(c, cv), self.node(c, cg)];
                            let ret = catch.and_then(|(d, g)| self.pad_on(d, g).map(|dg| self.node(d, dg))).or_else(|| u_gnd(self.xy(c, cg)).map(|g| self.node(ui, g)));
                            nodes.extend(ret);
                            out.push(lp(format!("{uref} output {} ({out_net})", self.m.footprints[c].reference), "output", nodes, true, w * 0.5));
                        }
                    }
                }
                // feedback: the FB pin's net, else a small net of the IC with a resistor to the output or to ground
                let taken = |n: &str| n.is_empty() || n == s || n == out_net || Some(n) == in_net || self.ground(n) || boot_nets.contains(n);
                let fb_ok = |n: &str| {
                    !taken(n) && (2..=5).contains(&self.net_size(n)) && self.parts_on(n, &[PartKind::Res]).iter().any(|&r| self.other_nets(r, n).iter().any(|o| *o == out_net || self.ground(o)))
                };
                let fb = u.pads.iter().find(|p| ps.fb_pin.is_match(&p.pinfunction) && !taken(&p.net)).map(|p| p.net.as_str()).or_else(|| {
                    let nets: BTreeSet<&str> = u.pads.iter().map(|p| p.net.as_str()).filter(|n| fb_ok(n) && self.parts_on(n, &[PartKind::Res]).iter().any(|&r| self.other_nets(r, n).contains(&out_net))).collect();
                    nets.into_iter().next()
                }).or_else(|| {
                    // a divider behind links or trim resistors: a small net of the IC with two or more resistors and
                    // nothing else on it
                    let nets: BTreeSet<&str> = u.pads.iter().map(|p| p.net.as_str()).filter(|n| {
                        let others: BTreeSet<usize> = self.pads_of.get(n).into_iter().flatten().map(|x| x.0).filter(|&f| f != ui).collect();
                        !taken(n) && (3..=5).contains(&self.net_size(n)) && others.len() >= 2 && others.iter().all(|&f| self.kinds[f] == PartKind::Res)
                    }).collect();
                    nets.into_iter().next()
                });
                if let Some(fbn) = fb {
                    if let Some(uf) = self.pad_on(ui, fbn) {
                        for r in self.parts_on(fbn, &[PartKind::Res]).into_iter().take(3) {
                            let Some(rp) = self.pad_on(r, fbn) else { continue };
                            let mut lpv = lp(format!("{uref} feedback {} ({fbn})", self.m.footprints[r].reference), "feedback", vec![self.node(ui, uf), self.node(r, rp)], false, w * 0.5);
                            for from in [self.node(ui, si), self.node(l, ls)] {
                                lpv.repel.push(Repel { node: 1, from, min: self.p.fb_keepaway });
                            }
                            out.push(lpv);
                        }
                    }
                }
            }
        }
    }

    fn bypass_loops(&self, out: &mut Vec<Loop>, used: &BTreeSet<usize>, skipped: &mut Vec<String>) {
        let nets: Vec<&str> = self.pads_of.keys().copied().collect();
        for v in nets {
            if self.ground(v) {
                continue;
            }
            let mut caps: Vec<(usize, usize, usize)> = self.caps_to_ground(v).into_iter().filter(|c| !used.contains(&c.0)).collect();
            if caps.is_empty() {
                continue;
            }
            let pins: Vec<(usize, usize)> = self.pads_of[v].iter().copied().filter(|&(f, _)| self.kinds[f] == PartKind::Ic && !self.ignored(f)).collect();
            let refs = |c: usize| self.m.footprints[c].reference.clone();
            if pins.is_empty() || !self.power(v) {
                // not a supply of an IC: a filter or timing capacitor, or a rail without a consumer
                if self.power(v) {
                    skipped.extend(caps.iter().map(|c| format!("{}: no IC pin on {v}", refs(c.0))));
                }
                continue;
            }
            let val = |c: usize| cap_uf(&self.m.footprints[c].value);
            caps.sort_by(|a, b| val(a.0).unwrap_or(f64::INFINITY).total_cmp(&val(b.0).unwrap_or(f64::INFINITY)).then(ref_key(&refs(a.0)).cmp(&ref_key(&refs(b.0)))));
            let mut served: Vec<usize> = vec![0; pins.len()];
            let mut round = 0usize;
            for (c, cv, cg) in caps {
                if let Some(uf) = val(c).filter(|u| *u >= self.p.bulk_min_uf) {
                    skipped.push(format!("{}: bulk ({uf} uF on {v})", refs(c)));
                    continue;
                }
                let at = self.xy(c, cv);
                let d = |k: usize| dist(self.xy(pins[k].0, pins[k].1), at);
                let pick = |round: usize| (0..pins.len()).filter(|&k| served[k] <= round && d(k) <= self.p.bypass_reach).min_by(|&a, &b| d(a).total_cmp(&d(b)).then(a.cmp(&b)));
                let k = match pick(round) {
                    Some(k) => k,
                    None => {
                        // every pin in reach has its capacitor of this round: the next round
                        match pick(usize::MAX) {
                            Some(k) => {
                                round = served[k];
                                k
                            }
                            None => {
                                let far = (0..pins.len()).map(d).fold(f64::INFINITY, f64::min);
                                skipped.push(format!("{}: {far:.1} mm from the nearest pin of {v} (bypass_reach {})", refs(c), self.p.bypass_reach));
                                continue;
                            }
                        }
                    }
                };
                let nth = served[k];
                served[k] += 1;
                let (u, up) = pins[k];
                let gnet = &self.m.footprints[c].pads[cg].net;
                let mut nodes = vec![self.node(c, cv), self.node(u, up)];
                let ug = self.pad_near(u, gnet, self.xy(u, up));
                if let Some(g) = ug {
                    nodes.push(self.node(u, g));
                    nodes.push(self.node(c, cg));
                }
                let uf = &self.m.footprints[u];
                out.push(Loop {
                    class: Class::Bypass,
                    kind: "bypass",
                    name: format!("{} bypass {}.{} ({v})", refs(c), uf.reference, uf.pads[up].num),
                    nodes,
                    closed: ug.is_some(),
                    // the first (smallest) capacitor of a pin weighs most
                    weight: self.p.bypass_weight * [1.0, 0.6, 0.4, 0.3][nth.min(3)],
                    repel: vec![],
                    behind: vec![],
                });
            }
        }
    }

    fn user_loops(&self, out: &mut Vec<Loop>) -> anyhow::Result<()> {
        for (i, u) in self.p.user.iter().enumerate() {
            let name = if u.name.is_empty() { format!("loop-{}", i + 1) } else { u.name.clone() };
            let mut nodes = vec![];
            for s in &u.nodes {
                let (r, pad) = match s.split_once('.') {
                    Some((r, p)) => (r, Some(p)),
                    None => (s.as_str(), None),
                };
                let fp = self.m.footprints.iter().position(|f| f.reference == r).ok_or_else(|| anyhow::anyhow!("[[loops.loop]] {name:?}: no footprint {r:?} on the board"))?;
                let pad = match pad {
                    Some(p) => Some(self.m.footprints[fp].pads.iter().position(|x| x.num == p).ok_or_else(|| anyhow::anyhow!("[[loops.loop]] {name:?}: {r} has no pad {p:?}"))?),
                    None => None,
                };
                nodes.push(Node { fp, pad, label: s.clone() });
            }
            let closed = u.closed.unwrap_or(nodes.len() >= 3);
            out.push(Loop { class: Class::User, kind: "user", name, nodes, closed, weight: u.weight.unwrap_or(self.p.converter_weight), repel: vec![], behind: vec![] });
        }
        Ok(())
    }
}

/// The critical loops of a board (module doc). Err: a declared loop names a part or pad the board does not have.
pub fn detect(m: &Model, p: &LoopParams) -> anyhow::Result<Detected> {
    let mut pads_of: BTreeMap<&str, Vec<(usize, usize)>> = BTreeMap::new();
    for (fi, f) in m.footprints.iter().enumerate() {
        for (pi, pd) in f.pads.iter().enumerate() {
            if !pd.net.is_empty() {
                pads_of.entry(pd.net.as_str()).or_default().push((fi, pi));
            }
        }
    }
    let d = Det { m, p, kinds: m.footprints.iter().map(|f| kind_of(f, p)).collect(), pads_of, zone_nets: m.zone_nets() };
    let mut out = Detected::default();
    if p.detect {
        d.connector_loops(&mut out.loops);
        let mut used = BTreeSet::new();
        d.converter_loops(&mut out.loops, &mut used);
        d.bypass_loops(&mut out.loops, &used, &mut out.skipped);
    }
    d.user_loops(&mut out.loops)?;
    out.loops.sort_by(|a, b| a.class.cmp(&b.class).then(a.name.cmp(&b.name)));
    out.skipped.sort();
    Ok(out)
}

// ------------------------------------------------------------------------------------------------ report

fn r3(v: f64) -> f64 {
    // + 0.0: an empty sum is -0.0
    (v * 1000.0).round() / 1000.0 + 0.0
}

/// The loops measured on model `at` (the model they were detected on, or the same board with parts moved: the
/// footprints are matched by index, which a placement never changes).
pub fn report(d: &Detected, at: &Model, p: &LoopParams) -> Value {
    let pos = |n: &Node| node_xy(at, n);
    let mut rows = vec![];
    // per class: loops, total length, worst length, its name, total area, worst area, cost
    type Sum = (usize, f64, f64, String, f64, f64, f64);
    let mut by: BTreeMap<&str, Sum> = BTreeMap::new();
    let (mut tl, mut ta, mut tc) = (0.0, 0.0, 0.0);
    for l in &d.loops {
        let ms = l.measure(&pos, p.area_weight);
        // protection in front of what it protects: no protected pad nearer to the connector pin than the part
        let order_ok = (!l.behind.is_empty()).then(|| l.behind.iter().all(|b| dist(pos(&l.nodes[0]), pos(b)) >= ms.length - 1e-9));
        let keepaway_ok = (!l.repel.is_empty()).then(|| l.repel.iter().all(|r| dist(pos(&l.nodes[r.node]), pos(&r.from)) >= r.min - 1e-9));
        let e = by.entry(l.class.name()).or_insert((0, 0.0, 0.0, String::new(), 0.0, 0.0, 0.0));
        e.0 += 1;
        e.1 += ms.length;
        if ms.length > e.2 || e.3.is_empty() {
            e.2 = ms.length;
            e.3 = l.name.clone();
        }
        e.4 += ms.area;
        e.5 = e.5.max(ms.area);
        e.6 += ms.cost;
        tl += ms.length;
        ta += ms.area;
        tc += ms.cost;
        let members: BTreeSet<&str> = l.nodes.iter().map(|n| at.footprints[n.fp].reference.as_str()).collect();
        rows.push(json!({"class": l.class.name(), "kind": l.kind, "name": l.name, "members": members, "nodes": l.nodes.iter().map(|n| n.label.clone()).collect::<Vec<_>>(),
            "closed": l.closed, "weight": l.weight, "length_mm": r3(ms.length), "area_mm2": r3(ms.area), "cost": r3(ms.cost), "order_ok": order_ok, "keepaway_ok": keepaway_ok}));
    }
    let classes: serde_json::Map<String, Value> = by
        .into_iter()
        .map(|(k, v)| (k.to_string(), json!({"loops": v.0, "total_length_mm": r3(v.1), "worst_length_mm": r3(v.2), "worst": v.3, "total_area_mm2": r3(v.4), "worst_area_mm2": r3(v.5), "cost": r3(v.6)})))
        .collect();
    json!({"loops": rows, "classes": classes, "total": {"loops": d.loops.len(), "length_mm": r3(tl), "area_mm2": r3(ta), "cost": r3(tc)}, "skipped": d.skipped})
}

/// Text table of a report (`after`: the same loops measured after a placement, shown next to the first).
pub fn table(rep: &Value, after: Option<&Value>) -> String {
    let mut s = String::new();
    let f = |v: &Value| v.as_f64().unwrap_or(0.0);
    let classes = rep["classes"].as_object().cloned().unwrap_or_default();
    for (name, c) in &classes {
        match after.map(|a| &a["classes"][name]) {
            Some(a) => s += &format!(
                "{name:<10} {:>4} loops  length {:>9.2} -> {:>9.2} mm  worst {:>7.2} -> {:>7.2} mm  area {:>9.2} -> {:>9.2} mm2  cost {:>9.1} -> {:>9.1}\n",
                c["loops"], f(&c["total_length_mm"]), f(&a["total_length_mm"]), f(&c["worst_length_mm"]), f(&a["worst_length_mm"]), f(&c["total_area_mm2"]), f(&a["total_area_mm2"]), f(&c["cost"]), f(&a["cost"])
            ),
            None => s += &format!(
                "{name:<10} {:>4} loops  length {:>9.2} mm  worst {:>7.2} mm ({})  area {:>9.2} mm2  cost {:>9.1}\n",
                c["loops"], f(&c["total_length_mm"]), f(&c["worst_length_mm"]), c["worst"].as_str().unwrap_or(""), f(&c["total_area_mm2"]), f(&c["cost"])
            ),
        }
    }
    let empty = vec![];
    let rows = rep["loops"].as_array().unwrap_or(&empty);
    for (i, l) in rows.iter().enumerate() {
        let flags = format!("{}{}", if l["order_ok"] == json!(false) { " !order" } else { "" }, if l["keepaway_ok"] == json!(false) { " !keepaway" } else { "" });
        let nodes = l["nodes"].as_array().map(|a| a.iter().filter_map(|x| x.as_str()).collect::<Vec<_>>().join(" > ")).unwrap_or_default();
        match after.and_then(|a| a["loops"].get(i)) {
            Some(a) => s += &format!("  {:<9} {:<16} {:>7.2} -> {:>7.2} mm  {:>8.2} -> {:>8.2} mm2  {}{}\n", l["class"].as_str().unwrap_or(""), l["kind"].as_str().unwrap_or(""), f(&l["length_mm"]), f(&a["length_mm"]), f(&l["area_mm2"]), f(&a["area_mm2"]), l["name"].as_str().unwrap_or(""), flags),
            None => s += &format!("  {:<9} {:<16} {:>7.2} mm  {:>8.2} mm2  {}  [{}]{}\n", l["class"].as_str().unwrap_or(""), l["kind"].as_str().unwrap_or(""), f(&l["length_mm"]), f(&l["area_mm2"]), l["name"].as_str().unwrap_or(""), nodes, flags),
        }
    }
    if let Some(sk) = rep["skipped"].as_array().filter(|a| !a.is_empty()) {
        s += &format!("  not loops: {}\n", sk.iter().filter_map(|x| x.as_str()).collect::<Vec<_>>().join("; "));
    }
    s
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    pub fn pad(num: &str, net: &str, x: f64, y: f64) -> Value {
        let (w, h) = (0.5, 0.5);
        json!({"num": num, "net": net, "x": x, "y": y, "w": w, "h": h, "layers": ["F.Cu"], "type": "smd",
               "poly": [[x - w / 2.0, y - h / 2.0], [x + w / 2.0, y - h / 2.0], [x + w / 2.0, y + h / 2.0], [x - w / 2.0, y + h / 2.0]]})
    }

    /// a two-pad part, pads 1 mm apart in x
    pub fn two(r: &str, value: &str, x: f64, y: f64, n1: &str, n2: &str) -> Value {
        json!({"ref": r, "value": value, "x": x, "y": y, "side": "F", "bbox": [x - 1.0, y - 0.5, x + 1.0, y + 0.5],
               "courtyard": [{"outer": [[x - 1.0, y - 0.5], [x + 1.0, y - 0.5], [x + 1.0, y + 0.5], [x - 1.0, y + 0.5]]}],
               "pads": [pad("1", n1, x - 0.5, y), pad("2", n2, x + 0.5, y)]})
    }

    /// a part with pads in a row at 1 mm pitch starting at (x, y): (number, net, pin name)
    pub fn multi(r: &str, value: &str, x: f64, y: f64, pins: &[(&str, &str, &str)]) -> Value {
        let n = pins.len() as f64;
        let pads: Vec<Value> = pins
            .iter()
            .enumerate()
            .map(|(i, (num, net, name))| {
                let mut p = pad(num, net, x + i as f64, y);
                p["pinfunction"] = json!(name);
                p
            })
            .collect();
        json!({"ref": r, "value": value, "x": x, "y": y, "side": "F", "bbox": [x - 0.5, y - 0.5, x + n - 0.5, y + 0.5],
               "courtyard": [{"outer": [[x - 0.5, y - 0.5], [x + n - 0.5, y - 0.5], [x + n - 0.5, y + 0.5], [x - 0.5, y + 0.5]]}], "pads": pads})
    }

    pub fn board(fps: Vec<Value>) -> Model {
        let mut nets = serde_json::Map::new();
        for f in &fps {
            for p in f["pads"].as_array().unwrap() {
                if let Some(n) = p["net"].as_str().filter(|n| !n.is_empty()) {
                    nets.insert(n.to_string(), json!({"class": "Default"}));
                }
            }
        }
        serde_json::from_value(json!({
            "layers": [{"id": 0, "name": "F.Cu"}, {"id": 31, "name": "B.Cu"}],
            "rules": {"copper_edge": 0.3, "hole_clearance": 0.25, "hole_to_hole": 0.25, "min_clearance": 0.0, "min_track": 0.1, "min_via_d": 0.4, "min_drill": 0.2},
            "netclasses": {"Default": {"clearance": 0.2, "track": 0.2, "via_d": 0.6, "via_drill": 0.3}},
            "nets": nets,
            "outline": [{"outer": [[0, 0], [80, 0], [80, 60], [0, 60]], "holes": []}],
            "outline_bbox": [0, 0, 80, 60],
            "footprints": fps, "tracks": [], "vias": [], "zones": []
        }))
        .unwrap()
    }

    fn params() -> LoopParams {
        LoopParams::new(&Config::default()).unwrap()
    }

    fn names(d: &Detected, class: Class) -> Vec<String> {
        d.loops.iter().filter(|l| l.class == class).map(|l| format!("{} {}", l.kind, l.nodes.iter().map(|n| n.label.as_str()).collect::<Vec<_>>().join(">"))).collect()
    }

    #[test]
    fn capacitor_values() {
        for (s, v) in [("100n", 0.1), ("0.1uF", 0.1), ("4u7", 4.7), ("22µF/10V", 22.0), ("1000pF", 0.001), ("10u 25V X5R", 10.0), ("1F", 1e6), ("2,2uF", 2.2), ("470 nF", 0.47), ("1m", 1000.0), ("100nF_0402", 0.1)] {
            let got = cap_uf(s).unwrap_or_else(|| panic!("{s}"));
            assert!((got - v).abs() <= 1e-9 * v.max(1.0), "{s}: {got}");
        }
        for s in ["", "DNP", "X7R", "0402", "C"] {
            assert_eq!(cap_uf(s), None, "{s}");
        }
    }

    #[test]
    fn part_kinds() {
        let p = params();
        let k = |r: &str, v: &str, lib: &str| kind_of(&Footprint { reference: r.into(), value: v.into(), lib_id: lib.into(), ..Default::default() }, &p);
        assert_eq!(k("C1", "100n", "C_0402"), PartKind::Cap);
        assert_eq!(k("R1", "10k", "R_0402"), PartKind::Res);
        assert_eq!(k("L2", "15uH SWPA6045S", "L_Sunlord"), PartKind::Inductor);
        assert_eq!(k("L3", "600R@100MHz", "L_0603"), PartKind::Ferrite);
        assert_eq!(k("L4", "BLM18PG121", "L_0603"), PartKind::Ferrite);
        assert_eq!(k("L5", "ACM2012 common mode", "L_CMC"), PartKind::Choke);
        assert_eq!(k("FB1", "120R", "L_0603"), PartKind::Ferrite);
        assert_eq!(k("F1", "500mA", "Fuse_1206"), PartKind::Fuse);
        assert_eq!(k("D7", "SMBJ33CA", "D_SMB"), PartKind::Tvs);
        assert_eq!(k("D39", "PSM712-LF-T7", "SOT-23"), PartKind::Tvs);
        assert_eq!(k("D8", "SS210", "D_SMA"), PartKind::Diode);
        assert_eq!(k("D1", "LED KT-0603R", "LED_0603_1608Metric"), PartKind::Other);
        assert_eq!(k("U5", "USBLC6-2SC6", "SOT-23-6"), PartKind::EsdArray);
        assert_eq!(k("U6", "TPS5430DDAR", "SO-8"), PartKind::Ic);
        assert_eq!(k("J2", "USB-C", "USB_C_Receptacle"), PartKind::Connector);
        assert_eq!(k("X9", "", "Connector_PinHeader_2.54mm:PinHeader_1x04"), PartKind::Connector);
        assert_eq!(k("TP1", "", "TestPoint"), PartKind::Other);
        assert_eq!(k("T1", "common-mode choke", "x"), PartKind::Choke);
        assert_eq!(k("Q1", "AO3400", "SOT-23"), PartKind::Other);
        assert_eq!((prefix("FB12"), prefix("c3"), prefix("12")), ("FB".to_string(), "C".to_string(), String::new()));
    }

    /// USB data lines with an ESD array, a series resistor and a ferrite; a 24 V input with a series diode and a
    /// TVS behind it; a clamp diode on an input.
    pub fn protection_board() -> Model {
        board(vec![
            multi("J1", "USB", 5.0, 5.0, &[("1", "VBUS", ""), ("2", "DP", ""), ("3", "DN", ""), ("4", "GND", ""), ("5", "IN1", ""), ("6", "P_IN", "")]),
            multi("U5", "USBLC6-2SC6", 30.0, 30.0, &[("1", "DP", ""), ("2", "GND", ""), ("3", "DN", ""), ("5", "VBUS", "")]),
            two("R1", "22R", 40.0, 10.0, "DP", "DP_MCU"),
            two("FB1", "600R", 50.0, 10.0, "VBUS", "+5V"),
            multi("U1", "MCU", 60.0, 40.0, &[("1", "DP_MCU", ""), ("2", "DN", ""), ("3", "+5V", ""), ("4", "GND", ""), ("5", "IN1", ""), ("6", "LEDK", "")]),
            two("D6", "SS210", 20.0, 50.0, "P_IN", "+24V"),
            two("D7", "SMBJ33CA", 45.0, 50.0, "+24V", "GND"),
            two("D2", "BAT54", 12.0, 20.0, "IN1", "+3V3"),
            // not protection: a diode that is on no connector net, an LED, a pull-up on a connector net
            two("D9", "1N4148", 70.0, 50.0, "X1", "X2"),
            two("D1", "LED red", 70.0, 20.0, "LEDK", "LEDA"),
            two("R9", "10k", 15.0, 12.0, "IN1", "+3V3"),
            two("R8", "1k", 72.0, 22.0, "LEDA", "+3V3"),
        ])
    }

    #[test]
    fn connector_protection_is_found_and_plain_diodes_are_not() {
        let m = protection_board();
        let d = detect(&m, &params()).unwrap();
        let got = names(&d, Class::Connector);
        let want = [
            "tvs J1.2>U5.1",      // ESD array on DP
            "series J1.2>R1.1",   // series resistor on DP (the net has 3 pads)
            "tvs J1.3>U5.3",      // ESD array on DN
            "tvs J1.1>U5.5",      // ESD array on VBUS
            "series J1.1>FB1.1",  // ferrite in VBUS
            "diode J1.5>D2.1",    // clamp to +3V3
            "diode J1.6>D6.1",    // series diode of the 24 V input
            "tvs-2 D6.2>D7.1",    // the TVS behind it
        ];
        for w in want {
            assert!(got.iter().any(|g| g == w), "missing {w}: {got:#?}");
        }
        assert_eq!(got.len(), want.len(), "{got:#?}");
        // D9 (no connector net), D1 (LED) and R9 (pull-up to a rail) are in no loop
        for r in ["D9", "D1", "R9", "R8"] {
            assert!(!d.loops.iter().any(|l| l.nodes.iter().any(|n| n.label.starts_with(&format!("{r}.")))), "{r} is not protection");
        }
        // the report says the ESD array is behind the MCU pin on DN (25 mm vs 55 mm is fine: in front)
        let rep = report(&d, &m, &params());
        let row = rep["loops"].as_array().unwrap().iter().find(|l| l["name"].as_str().unwrap().contains("tvs U5 (DN)")).unwrap();
        assert_eq!(row["order_ok"], json!(true));
        assert_eq!(rep["classes"]["connector"]["loops"], json!(8));
        // move the MCU next to the connector: the ESD array is now behind what it protects
        let mut m2 = m.clone();
        let u1 = m2.footprints.iter_mut().find(|f| f.reference == "U1").unwrap();
        for p in u1.pads.iter_mut() {
            p.x -= 52.0;
            p.y -= 33.0;
        }
        let rep2 = report(&d, &m2, &params());
        let row = rep2["loops"].as_array().unwrap().iter().find(|l| l["name"].as_str().unwrap().contains("tvs U5 (DN)")).unwrap();
        assert_eq!(row["order_ok"], json!(false));
        assert!(table(&rep2, None).contains("!order"));
    }

    /// An asynchronous buck (no pin names: found by its structure) with bootstrap, catch diode, divider, and a
    /// load IC with bypass capacitors.
    pub fn buck_board(pin_names: bool) -> Model {
        let n = |s: &'static str| if pin_names { s } else { "" };
        board(vec![
            multi("U6", "TPS5430", 20.0, 20.0, &[("1", "BOOT", n("BOOT")), ("4", "FB", n("VSENSE")), ("6", "GND", n("GND")), ("7", "VIN", n("VIN")), ("8", "PH", n("PH"))]),
            two("L2", "15uH", 40.0, 30.0, "PH", "+3V3"),
            two("D8", "SS210", 35.0, 10.0, "PH", "GND"),
            two("C1", "10n", 10.0, 30.0, "BOOT", "PH"),
            two("C2", "10u", 5.0, 10.0, "VIN", "GND"),
            two("C3", "100n", 15.0, 5.0, "VIN", "GND"),
            two("C4", "22u", 55.0, 30.0, "+3V3", "GND"),
            two("R1", "10k", 30.0, 40.0, "+3V3", "FB"),
            two("R2", "3k3", 24.5, 21.5, "FB", "GND"),
            multi("U1", "MCU", 60.0, 50.0, &[("1", "+3V3", n("VDD")), ("2", "GND", n("VSS")), ("3", "+3V3", n("VDD")), ("4", "GND", n("VSS")), ("5", "AIN", n("PA0"))]),
            two("C10", "100n", 50.0, 45.0, "+3V3", "GND"),
            two("C11", "100n", 70.0, 55.0, "+3V3", "GND"),
            two("C12", "1u", 66.0, 45.0, "+3V3", "GND"),
            // not bypass capacitors: bulk, on a rail without an IC pin, on a signal, and out of reach
            two("C20", "100uF", 60.0, 40.0, "+3V3", "GND"),
            two("C21", "100n", 5.0, 50.0, "+12V", "GND"),
            two("C22", "1n", 62.0, 53.0, "AIN", "GND"),
        ])
    }

    #[test]
    fn buck_converter_loops_by_structure_and_by_pin_names() {
        for pin_names in [false, true] {
            let m = buck_board(pin_names);
            let d = detect(&m, &params()).unwrap();
            let got = names(&d, Class::Converter);
            let want = [
                "switch-inductor U6.8>L2.1",
                "bootstrap U6.1>C1.1>C1.2>U6.8",
                "hot-loop C3.1>U6.7>U6.8>D8.1>D8.2>C3.2", // the input capacitor nearest to VIN closes the hot loop
                "input-cap C2.1>U6.7",
                "output L2.2>C4.1>C4.2>D8.2",
                "output L2.2>C10.1>C10.2>D8.2",
                "feedback U6.4>R1.2",
                "feedback U6.4>R2.1",
            ];
            for w in want {
                assert!(got.iter().any(|g| g == w), "pin names {pin_names}: missing {w}: {got:#?}");
            }
            assert_eq!(got.len(), want.len(), "pin names {pin_names}: {got:#?}");
            // R2 sits 1.5 mm from the switch pin: inside the 3 mm keep-away, and that costs
            let rep = report(&d, &m, &params());
            let rows = rep["loops"].as_array().unwrap();
            let r2 = rows.iter().find(|l| l["name"].as_str().unwrap().contains("feedback R2")).unwrap();
            assert_eq!(r2["keepaway_ok"], json!(false));
            let r1 = rows.iter().find(|l| l["name"].as_str().unwrap().contains("feedback R1")).unwrap();
            assert_eq!(r1["keepaway_ok"], json!(true));
            let fb = d.loops.iter().find(|l| l.name.contains("feedback R2")).unwrap();
            let plain = Loop { repel: vec![], ..fb.clone() };
            let pos = |n: &Node| node_xy(&m, n);
            assert!(fb.measure(&pos, 0.25).cost > plain.measure(&pos, 0.25).cost + 1.0);
            // hot loop: six nodes, closed, with an area
            let hot = rows.iter().find(|l| l["kind"] == json!("hot-loop")).unwrap();
            assert!(hot["area_mm2"].as_f64().unwrap() > 10.0 && hot["closed"] == json!(true));
            assert!(table(&rep, None).contains("!keepaway"));
        }
    }

    #[test]
    fn bypass_caps_take_the_nearest_free_pin_smallest_first() {
        let m = buck_board(false);
        let d = detect(&m, &params()).unwrap();
        let got = names(&d, Class::Bypass);
        // C10 is the buck's second output capacitor (class converter wins). C11 (100n) is taken first and goes to
        // its nearest pin U1.3; C12 (1u) then gets the pin that is still free, U1.1, although U1.3 is nearer.
        assert_eq!(got, ["bypass C11.1>U1.3>U1.2>C11.2", "bypass C12.1>U1.1>U1.2>C12.2"], "{:#?}", d.skipped);
        let w: Vec<f64> = d.loops.iter().filter(|l| l.class == Class::Bypass).map(|l| l.weight).collect();
        assert_eq!(w, [3.0, 3.0]);
        // negative cases, each with its reason
        let sk = d.skipped.join("\n");
        assert!(sk.contains("C20: bulk (100 uF on +3V3)"), "{sk}");
        assert!(sk.contains("C21: no IC pin on +12V"), "{sk}");
        assert!(!sk.contains("C22"), "a filter capacitor on a signal is simply not a candidate: {sk}");
        for r in ["C20", "C21", "C22"] {
            assert!(!d.loops.iter().any(|l| l.nodes.iter().any(|n| n.label.starts_with(&format!("{r}.")))), "{r} is not a bypass capacitor");
        }
        // a small capacitor far from every IC pin is not one either
        let mut far = m.clone();
        let c11 = far.footprints.iter_mut().find(|f| f.reference == "C11").unwrap();
        for p in c11.pads.iter_mut() {
            p.x = 2.0;
            p.y = 58.0;
        }
        let d2 = detect(&far, &params()).unwrap();
        assert!(d2.skipped.iter().any(|s| s.starts_with("C11: ") && s.contains("from the nearest pin")), "{:?}", d2.skipped);
        assert!(!names(&d2, Class::Bypass).iter().any(|n| n.contains("C11")));
        // a third capacitor on a net with two pins goes to a second round at lower weight
        let mut three = m.clone();
        three.footprints.push(serde_json::from_value(two("C13", "100n", 61.0, 47.0, "+3V3", "GND")).unwrap());
        let d3 = detect(&three, &params()).unwrap();
        let w: Vec<(String, f64)> = d3.loops.iter().filter(|l| l.class == Class::Bypass).map(|l| (l.nodes[0].label.clone(), l.weight)).collect();
        assert_eq!(w.len(), 3);
        assert!(w.iter().filter(|x| x.1 == 3.0).count() == 2 && w.iter().any(|x| (x.1 - 1.8).abs() < 1e-9), "{w:?}");
    }

    #[test]
    fn boost_and_synchronous_converters() {
        // boost: inductor from the input to the switch node, diode from the switch node to the output
        let boost = board(vec![
            multi("U2", "boost", 20.0, 20.0, &[("1", "SW", ""), ("2", "GND", ""), ("3", "VBAT", ""), ("4", "FBB", "")]),
            two("L1", "4.7uH", 15.0, 10.0, "VBAT", "SW"),
            two("D1", "SS14", 30.0, 15.0, "SW", "+12V"),
            two("C1", "10u", 40.0, 15.0, "+12V", "GND"),
            two("C2", "10u", 5.0, 10.0, "VBAT", "GND"),
            two("R1", "100k", 35.0, 25.0, "+12V", "FBB"),
            two("R2", "10k", 25.0, 25.0, "FBB", "GND"),
        ]);
        let got = names(&detect(&boost, &params()).unwrap(), Class::Converter);
        for w in ["switch-inductor U2.1>L1.2", "hot-loop U2.1>D1.1>D1.2>C1.1>C1.2>U2.2", "input-cap C2.1>L1.1", "feedback U2.4>R1.2", "feedback U2.4>R2.1"] {
            assert!(got.iter().any(|g| g == w), "missing {w}: {got:#?}");
        }
        // synchronous buck with pin names only (net names say nothing): the hot loop returns through the IC's ground
        let sync = board(vec![
            multi("U3", "sync", 20.0, 20.0, &[("1", "N1", "LX"), ("2", "GND", "PGND"), ("3", "N2", "VIN"), ("4", "N3", "FB")]),
            two("L1", "2.2uH", 15.0, 10.0, "N1", "N4"),
            two("C1", "10u", 30.0, 20.0, "N2", "GND"),
            two("C2", "22u", 5.0, 10.0, "N4", "GND"),
        ]);
        let got = names(&detect(&sync, &params()).unwrap(), Class::Converter);
        assert_eq!(got, ["hot-loop C1.1>U3.3>U3.2>C1.2", "output L1.2>C2.1>C2.2>U3.2", "switch-inductor U3.1>L1.1"]);
        // a divider whose resistors reach the output and ground through other parts is still the feedback divider
        let mut linked = sync.clone();
        for f in [two("R1", "10k", 25.0, 25.0, "N3", "FB_T"), two("R2", "120R", 27.0, 25.0, "N3", "FB_B"), two("R3", "0R", 29.0, 25.0, "FB_T", "N4")] {
            linked.footprints.push(serde_json::from_value(f).unwrap());
        }
        let got = names(&detect(&linked, &params()).unwrap(), Class::Converter);
        assert!(got.contains(&"feedback U3.4>R1.1".to_string()) && got.contains(&"feedback U3.4>R2.1".to_string()), "{got:#?}");
        // an inductor on an IC pin with no other sign of a converter (an LC filter of a supply pin) is none
        let filter = board(vec![multi("U4", "adc", 20.0, 20.0, &[("1", "AVDD", ""), ("2", "GND", "")]), two("L1", "10uH", 10.0, 20.0, "+3V3", "AVDD"), two("C1", "100n", 22.0, 22.0, "AVDD", "GND")]);
        let d = detect(&filter, &params()).unwrap();
        assert!(names(&d, Class::Converter).is_empty());
        assert_eq!(names(&d, Class::Bypass), ["bypass C1.1>U4.1>U4.2>C1.2"]);
    }

    #[test]
    fn declared_loops_patterns_and_switches() {
        let m = buck_board(false);
        let mut cfg = Config::parse("[loops]\ndetect = false\n[[loops.loop]]\nname = 'ref'\nnodes = ['U1.5', 'C22.1', 'C22.2', 'U1']\nweight = 9.0\n[[loops.loop]]\nnodes = ['R1', 'R2.1']\n").unwrap();
        cfg.validate().unwrap();
        let d = detect(&m, &LoopParams::new(&cfg).unwrap()).unwrap();
        assert_eq!(d.loops.len(), 2, "detect = false leaves only the declared loops");
        let l = &d.loops[1];
        assert_eq!((l.name.as_str(), l.class, l.closed, l.weight, l.nodes.len()), ("ref", Class::User, true, 9.0, 4));
        assert_eq!((d.loops[0].name.as_str(), d.loops[0].closed, d.loops[0].nodes[0].pad), ("loop-2", false, None));
        // the origin node follows the footprint, a pad node its pad
        assert_eq!(node_xy(&m, &l.nodes[3]), (60.0, 50.0));
        assert_eq!(node_xy(&m, &l.nodes[0]), (64.0, 50.0));
        // unknown parts and pads are errors, as are bad numbers
        for bad in ["[[loops.loop]]\nnodes = ['U99.1', 'C1.1']\n", "[[loops.loop]]\nnodes = ['U1.77', 'C1.1']\n"] {
            let c = Config::parse(bad).unwrap();
            assert!(detect(&m, &LoopParams::new(&c).unwrap()).is_err(), "{bad}");
        }
        for bad in ["[[loops.loop]]\nnodes = ['U1.1']\n", "[loops]\nbypass_weight = -1\n", "[loops]\nbulk_min_uf = 0\n", "[loops]\nbypass_reach = 0\n", "[loops]\nfb_keepaway = 99\n", "[loops]\nmax_net_pads = 1\n", "[loops]\nground = '('\n", "[[loops.loop]]\nnodes = ['U1.1', 'C1.1']\nweight = -2\n"] {
            let c = Config::parse(bad).unwrap();
            assert!(LoopParams::new(&c).is_err(), "{bad}");
            assert!(Config::parse(bad).unwrap().validate().is_err(), "{bad}");
        }
        assert!(Config::parse("[loops]\nbogus = 1\n").is_err());
        // patterns: with another ground name nothing is a bypass capacitor; ignoring U1 leaves the buck's loops
        let c = Config::parse("[loops]\nground = 'EARTH'\n").unwrap();
        let d = detect(&m, &LoopParams::new(&c).unwrap()).unwrap();
        assert!(names(&d, Class::Bypass).is_empty());
        let c = Config::parse("[loops]\nignore = 'U1|C11'\nbulk_min_uf = 0.5\n").unwrap();
        let d = detect(&m, &LoopParams::new(&c).unwrap()).unwrap();
        assert!(names(&d, Class::Bypass).is_empty(), "{:?}", names(&d, Class::Bypass));
        assert!(!names(&d, Class::Converter).is_empty());
    }

    #[test]
    fn measures_and_the_report() {
        let l = Loop {
            class: Class::User,
            kind: "user",
            name: "sq".into(),
            nodes: (0..4).map(|i| Node { fp: i, pad: None, label: format!("P{i}") }).collect(),
            closed: true,
            weight: 2.0,
            repel: vec![],
            behind: vec![],
        };
        let pts = [(0.0, 0.0), (3.0, 0.0), (3.0, 4.0), (0.0, 4.0)];
        let ms = l.measure(&|n: &Node| pts[n.fp], 0.5);
        assert_eq!((ms.length, ms.area, ms.cost), (14.0, 12.0, 2.0 * (14.0 + 6.0)));
        let open = Loop { closed: false, ..l.clone() };
        let ms = open.measure(&|n: &Node| pts[n.fp], 0.5);
        assert_eq!((ms.length, ms.area), (10.0, 0.0));
        assert_eq!(l.fps(), [0, 1, 2, 3]);
        // the report totals the classes and names the worst loop; the before / after table shows both
        let m = buck_board(false);
        let p = params();
        let d = detect(&m, &p).unwrap();
        let rep = report(&d, &m, &p);
        assert_eq!(rep["total"]["loops"], json!(d.loops.len()));
        let conv = &rep["classes"]["converter"];
        assert_eq!(conv["loops"], json!(8));
        assert!(conv["worst"].as_str().unwrap().contains("U6"));
        let sum: f64 = rep["loops"].as_array().unwrap().iter().map(|l| l["cost"].as_f64().unwrap()).sum();
        assert!((sum - rep["total"]["cost"].as_f64().unwrap()).abs() < 0.05);
        let t = table(&rep, Some(&rep));
        assert!(t.contains("converter") && t.contains("->") && t.contains("not loops: C20: bulk"), "{t}");
        assert!(table(&rep, None).contains("[U6.8 > L2.1]"));
    }
}
