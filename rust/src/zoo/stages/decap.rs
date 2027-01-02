//! `decap-place` (Pre): constrained placement of named decoupling capacitors (`kopt place --decap`, `[decap]`).
//!
//! A capacitor under a BGA can sit on the spots the BGA's escape needs (the dog-bone via pockets between the balls
//! of the reserved nets, e.g. the DRAM balls of a DDR controller). This stage moves each part matched by `parts`
//! to the nearest spot (from where it is) that
//!
//! * is a legal placement (`placement::World::legal`: courtyard inside the board and clear of the other
//!   courtyards, pad clearances, keep-outs), on the part's own side, optionally turned by quarter turns;
//! * keeps every pad, stub and via `pocket_r` mm clear of the reserved pockets: the four diagonal points at half
//!   the ball pitch around every pad of `reserve_refs` whose net matches `reserve` (a through via there needs
//!   every layer clear);
//! * keeps a short loop: the rail pad (the pad that is not on a `ground` net) within `max_loop` mm of the nearest
//!   pad of its net on an `ic` footprint;
//! * connects every pad again, each with a straight stub of its net's width to own-net copper within `stub_max`
//!   (a via, or a track end), or to a new through via (`via` = diameter, drill; default the net's via there,
//!   a `[[rules.region]]` via inside a BGA region) beside the pad that lands in a
//!   filled zone of its net on an inner layer (the plane); the via's hole stays `vip_gap` outside every pad (no
//!   via in pad). Every stub and via is checked exactly (`check_new_copper`; with `[rules] region_clearance` a
//!   region's clearance applies inside it) against the board without the part's old copper, and against the
//!   part's own pads of other nets.
//!
//! The part's old copper (tracks with an end on its pads, and the vias that only those tracks reached) is removed
//! first; a part with no such spot stays where it is with its copper. Candidates: a square grid of `step` mm
//! within `radius` mm, nearest first (then the fewest quarter turns), so the result is deterministic. Parts are
//! placed one after the other (natural reference order), each seeing the ones before at their new places. The
//! side never changes, so `[gate] bottom_allow` / side rules hold as they did.
//!
//! Without a `[decap]` section (or with no part matched) the stage is the identity.

use std::collections::{BTreeMap, BTreeSet};

use serde_json::json;

use crate::config::{net_match, rx, DecapCfg};
use crate::geom::{dist, point_in_poly, Shape, P};
use crate::model::{Footprint, Model, Track, Via};
use crate::obstacles::{check_new_copper, NetRoute, NewVia, Routes, Seg};
use crate::placement::{posed, PlaceParams, Placed, Pose, World};
use crate::rules::Rules;
use crate::zoo::registry::Registry;
use crate::zoo::{Board, Ctx, Kind, Stage};

pub fn register(r: &mut Registry) {
    r.stage(DecapPlace, "named decoupling caps moved to the nearest legal spot clear of the reserved BGA escape pockets, short loop to their rail pads, own stubs / plane vias, no via in pad");
}

pub struct DecapPlace;

/// `[decap]` with its patterns compiled and its defaults filled in.
pub struct Params {
    pub parts: regex::Regex,
    pub ic: regex::Regex,
    pub reserve: Option<regex::Regex>,
    pub reserve_refs: regex::Regex,
    pub ground: regex::Regex,
    pub pocket_r: f64,
    pub max_loop: f64,
    pub radius: f64,
    pub step: f64,
    /// None: the net's via at the spot (`Rules::via_at`: a region's via inside a BGA region)
    pub via: Option<(f64, f64)>,
    pub stub_max: f64,
    pub vip_gap: f64,
    pub rotate: bool,
    pub stub_width: Option<f64>,
}

impl Params {
    pub fn new(c: &DecapCfg) -> anyhow::Result<Params> {
        let parts = c.parts.as_deref().ok_or_else(|| anyhow::anyhow!("[decap] parts is required"))?;
        let ic = c.ic.as_deref().ok_or_else(|| anyhow::anyhow!("[decap] ic is required (the footprints whose rail pads the caps serve)"))?;
        let p = Params {
            parts: rx(parts)?,
            ic: rx(ic)?,
            reserve: c.reserve.as_deref().map(rx).transpose()?,
            reserve_refs: rx(c.reserve_refs.as_deref().unwrap_or(ic))?,
            ground: rx(c.ground.as_deref().unwrap_or("GND.*|VSS.*"))?,
            pocket_r: c.pocket_r.unwrap_or(0.30),
            max_loop: c.max_loop.unwrap_or(6.0),
            radius: c.radius.unwrap_or(8.0),
            step: c.step.unwrap_or(0.25),
            via: c.via.map(|v| (v[0], v[1])),
            stub_max: c.stub_max.unwrap_or(1.5),
            vip_gap: c.vip_gap.unwrap_or(0.10),
            rotate: c.rotate.unwrap_or(true),
            stub_width: c.stub_width,
        };
        anyhow::ensure!(
            p.step > 0.0 && p.radius >= 0.0 && p.max_loop > 0.0 && p.via.is_none_or(|v| v.0 > v.1 && v.1 > 0.0),
            "[decap]: step, radius, max_loop, via must be positive (via diameter above drill)"
        );
        Ok(p)
    }
}

/// The reserved pocket points: the four diagonal points at half the pitch around every pad of a `reserve_refs`
/// footprint whose net matches `reserve` (the pitch: the footprint's smallest pad-to-pad distance).
pub fn pockets(m: &Model, p: &Params) -> Vec<P> {
    let Some(re) = &p.reserve else { return vec![] };
    lattice(m, &p.reserve_refs, &|n| net_match(re, n))
}

/// The pocket points (diagonals at half the pitch) around the pads of footprints matching `refs` whose net `take`s.
fn lattice(m: &Model, refs: &regex::Regex, take: &dyn Fn(&str) -> bool) -> Vec<P> {
    let mut out = vec![];
    for f in m.footprints.iter().filter(|f| refs.is_match(&f.reference)) {
        let pitch = f.pads.iter().enumerate().flat_map(|(i, a)| f.pads.iter().skip(i + 1).map(move |b| dist((a.x, a.y), (b.x, b.y)))).filter(|d| *d > 1e-6).fold(f64::INFINITY, f64::min);
        if !pitch.is_finite() {
            continue;
        }
        let h = pitch / 2.0;
        let (s, c) = f.rot.to_radians().sin_cos();
        for pd in f.pads.iter().filter(|pd| !pd.net.is_empty() && take(&pd.net)) {
            for (dx, dy) in [(h, h), (h, -h), (-h, h), (-h, -h)] {
                out.push((pd.x + dx * c - dy * s, pd.y + dx * s + dy * c));
            }
        }
    }
    // one point per pocket (neighbouring balls share theirs), in a fixed order
    let mut seen = BTreeSet::new();
    out.retain(|q| seen.insert(((q.0 * 1e4).round() as i64, (q.1 * 1e4).round() as i64)));
    out.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    out
}

fn near_pocket(pk: &[P], q: P, r: f64) -> bool {
    pk.iter().any(|&c| dist(c, q) < r)
}

/// A shape within `r` of a pocket point.
fn shape_near_pocket(pk: &[P], s: &Shape, r: f64) -> bool {
    pk.iter().any(|&c| s.distance(&Shape::Point(c)) < r)
}

/// Indices of the tracks with an end on a pad of `f`, and of the vias that only those tracks reach.
fn attached(m: &Model, f: &Footprint) -> (BTreeSet<usize>, BTreeSet<usize>) {
    let on_pad = |net: &str, layer: &str, q: P| f.pads.iter().any(|pd| pd.net == net && pd.layers.iter().any(|l| l == layer) && pad_contains(pd, q, 0.0));
    let tr: BTreeSet<usize> = m.tracks.iter().enumerate().filter(|(_, t)| on_pad(&t.net, &t.layer, t.a) || on_pad(&t.net, &t.layer, t.b)).map(|(i, _)| i).collect();
    let mut vs = BTreeSet::new();
    for (vi, v) in m.vias.iter().enumerate() {
        let at = |t: &Track| t.net == v.net && (dist(t.a, (v.x, v.y)) <= v.d / 2.0 || dist(t.b, (v.x, v.y)) <= v.d / 2.0);
        let mine = tr.iter().any(|&i| at(&m.tracks[i]));
        let other = m.tracks.iter().enumerate().any(|(i, t)| !tr.contains(&i) && at(t));
        let pad = m.footprints.iter().flat_map(|g| g.pads.iter()).any(|pd| pd.net == v.net && pad_contains(pd, (v.x, v.y), v.d / 2.0));
        if mine && !other && !pad {
            vs.insert(vi);
        }
    }
    (tr, vs)
}

/// Is `q` on the copper of pad `pd` (grown by `grow`)?
fn pad_contains(pd: &crate::model::Pad, q: P, grow: f64) -> bool {
    match &pd.poly {
        Some(poly) if poly.len() >= 3 => point_in_poly(q, poly) || (0..poly.len()).any(|i| crate::geom::pseg(q, poly[i], poly[(i + 1) % poly.len()]) <= grow),
        _ => (q.0 - pd.x).abs() <= pd.w / 2.0 + grow && (q.1 - pd.y).abs() <= pd.h / 2.0 + grow,
    }
}

/// Distance from `q` to the pad's copper outline (0 inside).
fn pad_dist(pd: &crate::model::Pad, q: P) -> f64 {
    match &pd.poly {
        Some(poly) if poly.len() >= 3 => {
            if point_in_poly(q, poly) {
                0.0
            } else {
                (0..poly.len()).map(|i| crate::geom::pseg(q, poly[i], poly[(i + 1) % poly.len()])).fold(f64::INFINITY, f64::min)
            }
        }
        _ => {
            let dx = ((q.0 - pd.x).abs() - pd.w / 2.0).max(0.0);
            let dy = ((q.1 - pd.y).abs() - pd.h / 2.0).max(0.0);
            dx.hypot(dy)
        }
    }
}

/// A filled zone of `net` covers a via of diameter `d` at `q` on an inner layer (the via joins the plane).
fn lands_in_plane(m: &Model, net: &str, q: P, d: f64) -> bool {
    let outer = [m.layer_names().first().cloned().unwrap_or_default(), m.layer_names().last().cloned().unwrap_or_default()];
    m.zones.iter().filter(|z| z.net == net).any(|z| {
        z.fills.iter().filter(|(l, _)| !outer.contains(l)).any(|(_, polys)| {
            polys.iter().any(|ph| {
                point_in_poly(q, &ph.outer)
                    && !ph.holes.iter().any(|h| point_in_poly(q, h))
                    && (0..ph.outer.len()).all(|i| crate::geom::pseg(q, ph.outer[i], ph.outer[(i + 1) % ph.outer.len()]) >= d / 2.0)
            })
        })
    })
}

/// One way to connect a pad: the copper to add.
struct Link {
    route: NetRoute,
    via: Option<Via>,
    track: Option<Track>,
}

struct Job<'a> {
    m: &'a Model,
    rules: &'a Rules,
    world: &'a World,
    p: &'a Params,
    pk: &'a [P],
    /// pocket points of the `ic` ball fields that are not reserved: where a via fits between the balls
    free: &'a [P],
}

impl Job<'_> {
    /// Copper `r` of `net` legal: the exact check against the world, the part's own pads of other nets, and the
    /// pockets.
    fn legal(&self, f: &Footprint, net: &str, r: &NetRoute) -> bool {
        if !self.exact(net, r) {
            return false;
        }
        let clr = self.rules.max_clearance_all();
        for s in &r.segs {
            let sh = Shape::Line(vec![s.a, s.b]);
            if shape_near_pocket(self.pk, &sh, self.p.pocket_r + s.w / 2.0) {
                return false;
            }
            for pd in f.pads.iter().filter(|pd| pd.net != net && pd.layers.contains(&s.layer)) {
                let d = [s.a, s.b].iter().map(|&q| pad_dist(pd, q)).fold(f64::INFINITY, f64::min).min(seg_pad_dist(pd, s.a, s.b));
                if d < s.w / 2.0 + clr {
                    return false;
                }
            }
        }
        for v in &r.vias {
            if near_pocket(self.pk, v.xy, self.p.pocket_r + v.d / 2.0) {
                return false;
            }
            // no via in pad: the hole stays vip_gap outside every pad of the part and of the board (a through via
            // also passes the other side's pads), and clear of the part's other-net pads
            for pd in &f.pads {
                let d = pad_dist(pd, v.xy);
                if d < v.drill / 2.0 + self.p.vip_gap || (pd.net != net && d < v.d / 2.0 + clr) {
                    return false;
                }
            }
            let reach = 3.0;
            for pd in self.m.footprints.iter().filter(|g| g.reference != f.reference).flat_map(|g| g.pads.iter()) {
                if (pd.x - v.xy.0).abs() < reach && (pd.y - v.xy.1).abs() < reach && pad_dist(pd, v.xy) < v.drill / 2.0 + self.p.vip_gap {
                    return false;
                }
            }
        }
        true
    }

    /// The exact clearance check of new copper (`obstacles::check_new_copper`; with `[rules] region_clearance`
    /// the clearance of a region applies inside it).
    fn exact(&self, net: &str, r: &NetRoute) -> bool {
        let mut routes = Routes::new();
        routes.insert(net.to_string(), r.clone());
        check_new_copper(&self.world.obs, &routes, self.rules).is_empty()
    }

    /// The links of pad `pi` of `f`, best first: a stub to own-net copper, then a new via into the plane.
    fn link(&self, f: &Footprint, pi: usize) -> Option<Link> {
        let pd = &f.pads[pi];
        let net = pd.net.as_str();
        let layer = pd.layers.iter().find(|l| l.ends_with(".Cu") && !l.starts_with('*')).cloned().unwrap_or_else(|| if f.side == "B" { "B.Cu".into() } else { "F.Cu".into() });
        let c = (pd.x, pd.y);
        let w = self.p.stub_width.unwrap_or_else(|| self.rules.width_at(net, c.0, c.1, Some(&layer)));
        // stubs to existing vias / track ends of the net, nearest first
        let mut anchors: Vec<(f64, P)> = self
            .m
            .vias
            .iter()
            .filter(|v| v.net == net)
            .map(|v| (v.x, v.y))
            .chain(self.m.tracks.iter().filter(|t| t.net == net && t.layer == layer).flat_map(|t| [t.a, t.b]))
            .map(|q| (dist(c, q), q))
            .filter(|(d, _)| *d <= self.p.stub_max)
            .collect();
        anchors.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (_, q) in anchors {
            let r = NetRoute { segs: vec![Seg { layer: layer.clone(), a: c, b: q, w }], vias: vec![] };
            if self.legal(f, net, &r) {
                return Some(Link { track: Some(Track { net: net.into(), layer: layer.clone(), a: c, b: q, w, ..Default::default() }), via: None, route: r });
            }
        }
        // a new via beside the pad into the net's plane: the free ball-field pockets within reach (over a BGA a via
        // fits nowhere else), then 16 directions on rings from the nearest one where the hole clears the pad
        let drill0 = self.p.via.map(|v| v.1).unwrap_or_else(|| self.rules.via(net).1);
        let r0 = pd.w.min(pd.h) / 2.0 + drill0 / 2.0 + self.p.vip_gap;
        let mut spots: Vec<(f64, P)> = self.free.iter().map(|&q| (dist(c, q), q)).filter(|(e, _)| *e <= self.p.stub_max).collect();
        spots.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut pts: Vec<P> = spots.into_iter().map(|x| x.1).collect();
        for ring in 0..12 {
            let rr = r0 + ring as f64 * 0.1;
            if rr > self.p.stub_max {
                break;
            }
            for k in 0..16 {
                let a = std::f64::consts::PI * k as f64 / 8.0;
                pts.push((c.0 + rr * a.cos(), c.1 + rr * a.sin()));
            }
        }
        {
            for q in pts {
                let q = (crate::placement::stable(q.0), crate::placement::stable(q.1));
                let (d, drill) = self.p.via.unwrap_or_else(|| self.rules.via_at(net, q.0, q.1));
                if !lands_in_plane(self.m, net, q, d) {
                    continue;
                }
                let r = NetRoute { segs: vec![Seg { layer: layer.clone(), a: c, b: q, w }], vias: vec![NewVia { xy: q, d, drill, layers: None }] };
                if self.legal(f, net, &r) {
                    let cu = self.m.layer_names();
                    let via = Via {
                        net: net.into(),
                        x: q.0,
                        y: q.1,
                        d,
                        drill,
                        kind: "through".into(),
                        top: cu.first().cloned().unwrap_or_default(),
                        bot: cu.last().cloned().unwrap_or_default(),
                        ..Default::default()
                    };
                    return Some(Link { track: Some(Track { net: net.into(), layer: layer.clone(), a: c, b: q, w, ..Default::default() }), via: Some(via), route: r });
                }
            }
        }
        None
    }
}

/// A via of the board has its hole closer than `gap` to a pad of `f` (a through via passes every layer, so the pad's
/// layer does not matter; a blind via counts only on the layers it spans).
fn via_in_pad(vias: &[Via], f: &Footprint, gap: f64) -> bool {
    vias.iter().any(|v| {
        f.pads.iter().any(|pd| {
            let spans = v.kind == "through" || v.kind.is_empty() || pd.layers.iter().any(|l| l.starts_with('*') || *l == v.top || *l == v.bot);
            spans && pad_dist(pd, (v.x, v.y)) < v.drill / 2.0 + gap
        })
    })
}

fn seg_pad_dist(pd: &crate::model::Pad, a: P, b: P) -> f64 {
    let n = ((dist(a, b) / 0.02).ceil() as usize).max(1);
    (0..=n)
        .map(|i| {
            let t = i as f64 / n as f64;
            pad_dist(pd, (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t))
        })
        .fold(f64::INFINITY, f64::min)
}

impl Stage for DecapPlace {
    fn name(&self) -> &str {
        "decap-place"
    }
    fn kind(&self) -> Kind {
        Kind::Pre
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let Some(dc) = &ctx.cfg.decap else { return Ok(b.clone()) };
        let p = Params::new(dc)?;
        let mut m = b.model().clone();
        let mut refs: Vec<String> = m.footprints.iter().filter(|f| p.parts.is_match(&f.reference)).map(|f| f.reference.clone()).collect();
        refs.sort_by_key(|r| crate::tune::rules::natkey(r));
        if refs.is_empty() {
            return Ok(b.clone());
        }
        let rules = ctx.rules(b);
        let pk = pockets(&m, &p);
        let pk_set: BTreeSet<(i64, i64)> = pk.iter().map(|q| ((q.0 * 1e4).round() as i64, (q.1 * 1e4).round() as i64)).collect();
        let free: Vec<P> = lattice(&m, &p.ic, &|_| true).into_iter().filter(|q| !pk_set.contains(&((q.0 * 1e4).round() as i64, (q.1 * 1e4).round() as i64))).collect();
        let mut log = vec![];
        for r in refs {
            let Some(i) = m.footprints.iter().position(|f| f.reference == r) else { continue };
            let f0 = m.footprints[i].clone();
            let (tr, vs) = attached(&m, &f0);
            // the board without the part's copper: the world the part is placed in
            let mut bare = m.clone();
            bare.tracks = m.tracks.iter().enumerate().filter(|(k, _)| !tr.contains(k)).map(|(_, t)| t.clone()).collect();
            bare.vias = m.vias.iter().enumerate().filter(|(k, _)| !vs.contains(k)).map(|(_, v)| v.clone()).collect();
            let mut cfg = (*ctx.cfg).clone();
            cfg.place.movable = Some(regex::escape(&r));
            cfg.place.freeze = None;
            let pp = PlaceParams::new(&cfg)?;
            let world = World::new(&bare, &rules, &cfg, &pp, &|_| true, &|_| false)?;
            if !world.mov[i] {
                log.push(json!({"ref": r, "moved": false, "why": "not movable (locked, through-hole or an edge part)"}));
                continue;
            }
            let rail: Vec<usize> = (0..f0.pads.len()).filter(|&k| !f0.pads[k].net.is_empty() && !net_match(&p.ground, &f0.pads[k].net)).collect();
            let targets: BTreeMap<String, Vec<P>> = rail
                .iter()
                .map(|&k| {
                    let net = f0.pads[k].net.clone();
                    let pts = m.footprints.iter().filter(|g| p.ic.is_match(&g.reference)).flat_map(|g| g.pads.iter()).filter(|pd| pd.net == net).map(|pd| (pd.x, pd.y)).collect();
                    (net, pts)
                })
                .collect();
            let items: Vec<Vec<crate::obstacles::Item>> = bare.footprints.iter().map(|g| world.items_of(g)).collect();
            let bx: Vec<crate::zoo::stages::spread::Bx> = bare.footprints.iter().map(|g| crate::zoo::stages::spread::fp_box(g, &world.cu)).collect();
            let at = Placed { cur: &bare.footprints, items: &items, bx: &bx };
            let job = Job { m: &bare, rules: &rules, world: &world, p: &p, pk: &pk, free: &free };
            // candidates: nearest first, then fewest turns
            let n = (p.radius / p.step).floor() as i64;
            let mut cands: Vec<(f64, u8, P)> = vec![];
            for iy in -n..=n {
                for ix in -n..=n {
                    let d = (ix as f64 * p.step, iy as f64 * p.step);
                    let dd = d.0.hypot(d.1);
                    if dd <= p.radius + 1e-9 {
                        for k in 0..if p.rotate { 4u8 } else { 1 } {
                            cands.push((dd, k, d));
                        }
                    }
                }
            }
            cands.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)).then(a.2 .0.total_cmp(&b.2 .0)).then(a.2 .1.total_cmp(&b.2 .1)));
            let mut tried = 0usize;
            // why candidates failed: loop, pocket, placement, link (per pad), holes
            let mut why: BTreeMap<String, usize> = BTreeMap::new();
            let mut chosen = None;
            for (dd, k, d) in cands {
                if !ctx.budget.spend(8) {
                    break;
                }
                let pose = Pose { d, k };
                let f = posed(&f0, pose, &world.cu);
                // short loop: every rail pad near a pad of its net on the ic
                let loop_ok = rail.iter().all(|&q| targets[&f.pads[q].net].iter().map(|&t| dist(t, (f.pads[q].x, f.pads[q].y))).fold(f64::INFINITY, f64::min) <= p.max_loop);
                if !loop_ok {
                    *why.entry("loop".into()).or_default() += 1;
                    continue;
                }
                let its = world.items_of(&f);
                if its.iter().any(|it| shape_near_pocket(&pk, &it.shape, p.pocket_r + it.r)) {
                    *why.entry("pocket".into()).or_default() += 1;
                    continue;
                }
                tried += 1;
                let (ok, work) = world.legal(i, &f, &its, &at, &rules);
                ctx.budget.spend(work);
                if !ok {
                    *why.entry("placement".into()).or_default() += 1;
                    continue;
                }
                // no via in pad, existing vias included: a via of the pad's own net passes the clearance check, so
                // its hole is kept `vip_gap` outside every pad of the part here
                if via_in_pad(&bare.vias, &f, p.vip_gap) {
                    *why.entry("via in pad".into()).or_default() += 1;
                    continue;
                }
                let links: Vec<Option<Link>> = (0..f.pads.len()).map(|q| if f.pads[q].net.is_empty() { None } else { job.link(&f, q) }).collect();
                if let Some(q) = (0..f.pads.len()).find(|&q| !f.pads[q].net.is_empty() && links[q].is_none()) {
                    *why.entry(format!("no link for pad {}", f.pads[q].num)).or_default() += 1;
                    continue;
                }
                // the links of the part's pads together (two new vias must clear each other)
                let mut all = Routes::new();
                for l in links.iter().flatten() {
                    let e = all.entry(l.track.as_ref().map(|t| t.net.clone()).unwrap_or_default()).or_default();
                    e.segs.extend(l.route.segs.iter().cloned());
                    e.vias.extend(l.route.vias.iter().cloned());
                }
                let vias: Vec<(&String, &NewVia)> = all.iter().flat_map(|(n, r)| r.vias.iter().map(move |v| (n, v))).collect();
                let hole_ok = vias.iter().enumerate().all(|(a, (na, va))| {
                    vias.iter()
                        .skip(a + 1)
                        .all(|(nb, vb)| dist(va.xy, vb.xy) >= (va.drill + vb.drill) / 2.0 + rules.hole_to_hole && (na == nb || dist(va.xy, vb.xy) >= (va.d + vb.d) / 2.0 + rules.max_clearance_all()))
                });
                if !hole_ok {
                    *why.entry("holes".into()).or_default() += 1;
                    continue;
                }
                chosen = Some((dd, k, f, links));
                break;
            }
            match chosen {
                Some((dd, k, f, links)) => {
                    let (nt, nv) = (links.iter().flatten().filter(|l| l.track.is_some()).count(), links.iter().flatten().filter(|l| l.via.is_some()).count());
                    log.push(json!({"ref": r, "moved": true, "mm": (dd * 1000.0).round() / 1000.0, "turns": k, "x": f.x, "y": f.y, "ripped_tracks": tr.len(), "ripped_vias": vs.len(), "stubs": nt, "new_vias": nv, "tried": tried}));
                    bare.footprints[i] = f;
                    for l in links.into_iter().flatten() {
                        bare.tracks.extend(l.track);
                        bare.vias.extend(l.via);
                    }
                    m = bare;
                }
                None => log.push(json!({"ref": r, "moved": false, "why": "no legal spot", "tried": tried, "rejected": why})),
            }
        }
        ctx.event(self.name(), "place", json!({"parts": log, "pockets": pk.len()}));
        Ok(Board::new(m))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::Config;
    use crate::zoo::{guard, score};
    use serde_json::{json, Value};

    fn pad(num: &str, net: &str, x: f64, y: f64, w: f64, h: f64, layer: &str) -> Value {
        json!({"num": num, "net": net, "x": x, "y": y, "w": w, "h": h, "layers": [layer], "type": "smd",
               "poly": [[x - w / 2.0, y - h / 2.0], [x + w / 2.0, y - h / 2.0], [x + w / 2.0, y + h / 2.0], [x - w / 2.0, y + h / 2.0]]})
    }

    /// A 6 x 6 ball grid U1 (0.8 mm pitch) on B.Cu at (10, 10): the left three columns are DDR balls (`D<n>`), the
    /// right ones the rail `VR` and `GND`; a VR plane on In1 and a GND plane on In2 under the right half. C1 (0402 on
    /// F.Cu) sits over the DDR pockets with a stub to a VR ball via.
    fn board() -> Model {
        let mut balls = vec![];
        let mut nets = vec!["VR".to_string(), "GND".to_string()];
        for r in 0..6 {
            for c in 0..6 {
                let (x, y) = (8.0 + c as f64 * 0.8, 8.0 + r as f64 * 0.8);
                let net = if c < 3 {
                    format!("D{}", r * 3 + c)
                } else if (r + c) % 2 == 0 {
                    "VR".into()
                } else {
                    "GND".into()
                };
                if c < 3 {
                    nets.push(net.clone());
                }
                balls.push(pad(&format!("{}{}", (b'A' + r as u8) as char, c + 1), &net, x, y, 0.35, 0.35, "B.Cu"));
            }
        }
        let cap = vec![pad("1", "VR", 8.92, 9.2, 0.56, 0.62, "F.Cu"), pad("2", "GND", 9.88, 9.2, 0.56, 0.62, "F.Cu")];
        let ns: serde_json::Map<String, Value> = nets.iter().map(|n| (n.clone(), json!({"class": "Default"}))).collect();
        let square = |x0: f64, y0: f64, x1: f64, y1: f64| json!([{"outer": [[x0, y0], [x1, y0], [x1, y1], [x0, y1]], "holes": []}]);
        serde_json::from_value(json!({
            "layers": [{"id": 0, "name": "F.Cu"}, {"id": 1, "name": "In1.Cu"}, {"id": 2, "name": "In2.Cu"}, {"id": 31, "name": "B.Cu"}],
            "rules": {"copper_edge": 0.3, "hole_clearance": 0.2, "hole_to_hole": 0.2, "min_clearance": 0.0, "min_track": 0.1, "min_via_d": 0.4, "min_drill": 0.2},
            "netclasses": {"Default": {"clearance": 0.1, "track": 0.15, "via_d": 0.45, "via_drill": 0.3, "dp_width": 0.15, "dp_gap": 0.2}},
            "nets": ns,
            "outline": [{"outer": [[0, 0], [24, 0], [24, 20], [0, 20]], "holes": []}],
            "outline_bbox": [0, 0, 24, 20],
            "footprints": [
                {"ref": "U1", "x": 10.0, "y": 10.0, "side": "B", "bbox": [7.5, 7.5, 12.5, 12.5], "courtyard": [{"outer": [[7.5, 7.5], [12.5, 7.5], [12.5, 12.5], [7.5, 12.5]], "holes": []}], "pads": balls},
                {"ref": "C1", "x": 9.4, "y": 9.2, "side": "F", "bbox": [8.5, 8.75, 10.3, 9.65], "courtyard": [{"outer": [[8.5, 8.75], [10.3, 8.75], [10.3, 9.65], [8.5, 9.65]], "holes": []}], "pads": cap}
            ],
            "tracks": [{"net": "VR", "layer": "F.Cu", "a": [8.92, 9.2], "b": [8.92, 8.4], "w": 0.15}],
            "vias": [],
            "zones": [
                {"net": "VR", "layers": ["In1.Cu"], "filled": true, "fills": {"In1.Cu": square(10.0, 6.0, 16.0, 14.0)}, "outline": square(10.0, 6.0, 16.0, 14.0)},
                {"net": "GND", "layers": ["In2.Cu"], "filled": true, "fills": {"In2.Cu": square(10.0, 6.0, 16.0, 14.0)}, "outline": square(10.0, 6.0, 16.0, 14.0)}
            ]
        }))
        .unwrap()
    }

    fn cfg(extra: &str) -> Config {
        toml::from_str(&format!("[decap]\nparts = \"C1\"\nic = \"U1\"\nreserve = 'D\\d+'\nmax_loop = 4.0\n{extra}")).unwrap()
    }

    #[test]
    fn moves_the_cap_off_the_pockets_with_plane_vias() {
        let m = board();
        let b = Board::new(m.clone());
        let c = cfg("");
        let p = Params::new(c.decap.as_ref().unwrap()).unwrap();
        let pk = pockets(&m, &p);
        assert_eq!(pk.len(), 4 * 7, "the pocket lattice of the three DDR columns (4 x 7 points): {}", pk.len());
        let ctx = Ctx::new(c, 0, crate::zoo::Budget::unlimited());
        let out = DecapPlace.run(&b, &ctx).unwrap();
        let om = out.model();
        let c1 = om.footprints.iter().find(|f| f.reference == "C1").unwrap();
        assert!((c1.x, c1.y) != (9.4, 9.2), "C1 moved");
        assert_eq!(c1.side, "F");
        // nothing of C1 near a pocket; its pads connected (fast score: no open connection of VR / GND)
        for pd in &c1.pads {
            assert!(pk.iter().all(|&q| pad_dist(pd, q) >= p.pocket_r - 1e-9), "pad {} at a pocket", pd.num);
        }
        // the balls of the synthetic U1 are not tied to the planes, so count against the input: not worse, and
        // each cap pad has its own plane via now (the planes join it to nothing else here)
        let (s0, s1) = (score::fast(&b, &ctx), score::fast(&out, &ctx));
        for n in ["VR", "GND"] {
            assert!(s1.per_net.get(n).copied().unwrap_or(0) <= s0.per_net.get(n).copied().unwrap_or(0), "{n}: {:?} -> {:?}", s0.per_net, s1.per_net);
        }
        for pd in &c1.pads {
            let v = om.vias.iter().find(|v| v.net == pd.net).unwrap_or_else(|| panic!("no {} via", pd.net));
            assert!(dist((v.x, v.y), (pd.x, pd.y)) <= p.stub_max + 1e-9 && lands_in_plane(om, &pd.net, (v.x, v.y), v.d));
            assert!(om.tracks.iter().any(|t| t.net == pd.net && (t.a == (pd.x, pd.y) || t.b == (pd.x, pd.y))), "stub of pad {}", pd.num);
        }
        // the old stub is gone, the new copper legal, no via in a pad, loop short
        assert!(!om.tracks.iter().any(|t| t.a == (8.92, 9.2) && t.b == (8.92, 8.4)));
        assert!(guard::legality(&b, &out, &ctx.rules(&out)).1.is_empty());
        for v in &om.vias {
            assert!(om.footprints.iter().flat_map(|f| f.pads.iter()).all(|pd| pad_dist(pd, (v.x, v.y)) >= v.drill / 2.0 + p.vip_gap - 1e-9));
        }
        let rail = c1.pads.iter().find(|pd| pd.net == "VR").unwrap();
        let near = m.footprints[0].pads.iter().filter(|pd| pd.net == "VR").map(|pd| dist((pd.x, pd.y), (rail.x, rail.y))).fold(f64::INFINITY, f64::min);
        assert!(near <= 4.0, "loop {near}");
        // deterministic
        assert_eq!(DecapPlace.run(&b, &ctx).unwrap().hash(), out.hash());
    }

    /// An existing via of the pad's own net is legal copper for the clearance check; the part must still not be
    /// put down with a pad on it.
    #[test]
    fn never_lands_a_pad_on_an_existing_own_net_via() {
        let m = board();
        let c = cfg("");
        let p = Params::new(c.decap.as_ref().unwrap()).unwrap();
        let ctx = Ctx::new(c, 0, crate::zoo::Budget::unlimited());
        let first = DecapPlace.run(&Board::new(m.clone()), &ctx).unwrap();
        let spot = first.model().footprints.iter().find(|f| f.reference == "C1").unwrap().clone();
        // plant a VR via where the VR pad would land, tied to the plane, not to C1's copper
        let rail = spot.pads.iter().find(|pd| pd.net == "VR").unwrap();
        let mut m2 = m.clone();
        m2.vias.push(Via { net: "VR".into(), x: rail.x, y: rail.y, d: 0.45, drill: 0.3, kind: "through".into(), top: "F.Cu".into(), bot: "B.Cu".into(), ..Default::default() });
        assert!(via_in_pad(&m2.vias, &spot, p.vip_gap), "the planted via is under the first run's pad");
        let out = DecapPlace.run(&Board::new(m2.clone()), &ctx).unwrap();
        let c1 = out.model().footprints.iter().find(|f| f.reference == "C1").unwrap();
        assert!((c1.x, c1.y) != (9.4, 9.2), "C1 still moves");
        assert!((c1.x, c1.y) != (spot.x, spot.y) || c1.pads.iter().zip(&spot.pads).any(|(a, b)| (a.x, a.y) != (b.x, b.y)), "not the spot over the via");
        assert!(!via_in_pad(&out.model().vias, c1, p.vip_gap), "no via hole within vip_gap of a pad of C1");
        assert!(out.model().vias.iter().any(|v| (v.x, v.y) == (rail.x, rail.y)), "the planted via stays");
    }

    #[test]
    fn via_in_pad_respects_the_span_of_a_blind_via() {
        let f = board().footprints.into_iter().find(|f| f.reference == "C1").unwrap();
        let at = |kind: &str, top: &str, bot: &str| vec![Via { net: "VR".into(), x: 8.92, y: 9.2, d: 0.45, drill: 0.3, kind: kind.into(), top: top.into(), bot: bot.into(), ..Default::default() }];
        assert!(via_in_pad(&at("through", "F.Cu", "B.Cu"), &f, 0.1));
        assert!(via_in_pad(&at("blind", "F.Cu", "In1.Cu"), &f, 0.1));
        assert!(!via_in_pad(&at("blind", "In2.Cu", "B.Cu"), &f, 0.1), "a via that does not reach the pad's layer");
        let mut far = at("through", "F.Cu", "B.Cu");
        far[0].x = 8.92 - 0.28 - 0.15 - 0.1 - 0.01;
        assert!(!via_in_pad(&far, &f, 0.1), "hole edge just over vip_gap from the pad edge");
    }

    #[test]
    fn no_spot_within_the_loop_limit_leaves_the_part() {
        let b = Board::new(board());
        let ctx = Ctx::new(cfg("radius = 0.5\n"), 0, crate::zoo::Budget::unlimited());
        assert_eq!(DecapPlace.run(&b, &ctx).unwrap().hash(), b.hash());
    }

    #[test]
    fn region_clearance_is_opt_in() {
        let m = board();
        let region = "[[rules.region]]\nname = \"bga\"\nfootprints = \"U1\"\nclearance = 0.05\n";
        let off = Rules::new(&m, &toml::from_str(region).unwrap());
        assert_eq!(off.clr_override("VR", &[(10.0, 10.0)], None), None, "off by default");
        let on = Rules::new(&m, &toml::from_str(&format!("[rules]\nregion_clearance = true\n{region}")).unwrap());
        assert_eq!(on.clr_override("VR", &[(10.0, 10.0), (9.0, 9.0)], None), Some(0.05));
        assert_eq!(on.clr_override("VR", &[(10.0, 10.0), (20.0, 10.0)], None), None, "one end outside the region");
        // the exact check follows it: a VR via 0.1 mm from a GND ball edge is illegal with the class 0.1, legal with 0.05
        let obs = crate::obstacles::Obstacles::new(&m, &off, &|_| false, true);
        let q = (10.4 + 0.175 + 0.1 + 0.2 - 0.03, 8.0);
        let mut r = Routes::new();
        r.insert("VR".into(), NetRoute { segs: vec![], vias: vec![NewVia { xy: q, d: 0.4, drill: 0.1, layers: None }] });
        assert!(!check_new_copper(&obs, &r, &off).is_empty());
        let obs_on = crate::obstacles::Obstacles::new(&m, &on, &|_| false, true);
        assert!(check_new_copper(&obs_on, &r, &on).is_empty(), "{:?}", check_new_copper(&obs_on, &r, &on));
    }

    #[test]
    fn identity_without_the_section() {
        let b = Board::new(board());
        assert_eq!(DecapPlace.run(&b, &Ctx::plain(0)).unwrap().hash(), b.hash());
        assert!(Params::new(&DecapCfg::default()).is_err());
    }
}
