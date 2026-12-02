//! Step 0 diagnostics of the general router (`kopt-rs route --diagnose DIR` writes DIR/diagnose.json).
//! Nothing here changes a routing decision. After a failed `route_net` the grid is probed with counterfactual masks
//! (restored before returning), and each iteration's conflict graph and legalizer effect is computed (not applied).

use serde_json::{json, Value};
use std::collections::{BTreeMap, BTreeSet, HashSet};
use std::time::Instant;

use super::general::{greedy_drop, Router};
use super::grid::{BLOCK, FREE};
use crate::geom::{Shape, P};
use crate::model::Model;
use crate::obstacles::{check_new_copper, Kind, Obstacles, Reason, Routes};
use super::general::pad_overs;
use crate::rules::Rules;

/// Counterfactual mask states used to name the cause of a failed connection.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Mode {
    /// as route_net sees it: the net's forbid cells are BLOCK
    AsRouted,
    /// forbid cells not applied
    NoForbid,
    /// copper of other nets (owner >= 0, not this net) freed, forbid applied
    FreeForeign,
    /// static BLOCK cells (edge, keepout, cells with two owners) freed, forbid applied
    FreeBlock,
}

impl Router {
    /// Connect the terminal components of `n` on the current masks, the loop of route_net without ACO.
    /// `full` searches the whole grid instead of the window. Leaves the masks as they are.
    pub(crate) fn connect_paths(&mut self, n: &str, full: bool) -> Option<Vec<Vec<usize>>> {
        let k = self.g.cls_of[n];
        let ni = self.g.ni[n];
        let plane = self.g.ny * self.g.nx;
        let mut comps = self.comps[n].clone();
        comps.sort_by_key(|c| c.len());
        if comps.len() < 2 {
            return None;
        }
        let mut tree: HashSet<usize> = comps[0].iter().cloned().collect();
        let mut remaining: Vec<Vec<usize>> = comps[1..].to_vec();
        let mut own: Vec<usize> = vec![];
        let mut paths: Vec<Vec<usize>> = vec![];
        let mut ok = true;
        while !remaining.is_empty() {
            let tg: Vec<usize> = remaining.concat();
            for &f in &tg {
                self.st.tgt[f] = 1;
            }
            let mut src: Vec<usize> = tree.iter().cloned().collect();
            src.sort();
            let path = self.search(k, ni, &src, &tg, full).0;
            for &f in &tg {
                self.st.tgt[f] = 0;
            }
            if path.is_empty() {
                ok = false;
                break;
            }
            let end = *path.last().unwrap();
            let j = remaining.iter().position(|c| c.contains(&end)).unwrap();
            tree.extend(path.iter().cloned());
            tree.extend(remaining[j].iter().cloned());
            remaining.remove(j);
            for w in path.windows(2) {
                if w[0] / plane != w[1] / plane {
                    let f2 = w[0] % plane;
                    self.st.own_vtmp[f2] += 1;
                    own.push(f2);
                }
            }
            paths.push(path);
        }
        for f2 in own {
            self.st.own_vtmp[f2] = 0;
        }
        if ok {
            Some(paths)
        } else {
            None
        }
    }

    /// Apply a counterfactual to the masks of `n`'s class; returns the saved masks for mask_restore.
    fn mask_mode(&mut self, n: &str, mode: Mode) -> (Vec<i32>, Vec<i32>) {
        let k = self.g.cls_of[n];
        let ni = self.g.ni[n];
        let saved = (self.g.mask[k].clone(), self.g.vmask[k].clone());
        match mode {
            Mode::FreeForeign => {
                for x in self.g.mask[k].iter_mut().chain(self.g.vmask[k].iter_mut()) {
                    if *x >= 0 && *x != ni {
                        *x = FREE;
                    }
                }
            }
            Mode::FreeBlock => {
                for x in self.g.mask[k].iter_mut().chain(self.g.vmask[k].iter_mut()) {
                    if *x == BLOCK {
                        *x = FREE;
                    }
                }
            }
            _ => {}
        }
        if mode != Mode::NoForbid {
            for &f in self.forbid.get(n).into_iter().flatten() {
                self.g.mask[k][f] = BLOCK;
            }
            for &f in self.forbid_v.get(n).into_iter().flatten() {
                self.g.vmask[k][f] = BLOCK;
            }
        }
        saved
    }

    fn mask_restore(&mut self, n: &str, saved: (Vec<i32>, Vec<i32>)) {
        let k = self.g.cls_of[n];
        self.g.mask[k] = saved.0;
        self.g.vmask[k] = saved.1;
    }

    /// Whether `n` would connect under one counterfactual. Masks are restored afterwards.
    pub fn probe(&mut self, n: &str, mode: Mode, full: bool) -> bool {
        let saved = self.mask_mode(n, mode);
        let ok = self.connect_paths(n, full).is_some();
        self.mask_restore(n, saved);
        ok
    }

    /// E5: the FreeForeign connection of `n` on the static masks, realised and checked with the exact rules
    /// (`check_new_copper` against the board's fixed copper). Each violation gets the worst obstacle, the edge-to-edge
    /// distance, the rule clearance, and the gap (rule minus distance). The grid's own over-mark (sag of the kernel
    /// radius) is reported next to it. Masks and paths are restored.
    pub fn e5(&mut self, n: &str, obs: &Obstacles, rules: &Rules) -> Value {
        let saved = self.mask_mode(n, Mode::FreeForeign);
        let paths = self.connect_paths(n, true);
        self.mask_restore(n, saved);
        let Some(paths) = paths else { return json!({"connects": false}) };
        let plane = self.g.ny * self.g.nx;
        let n_track_vias: usize = paths.iter().map(|p| p.windows(2).filter(|w| w[0] / plane != w[1] / plane).count()).sum();
        self.paths.insert(n.to_string(), paths);
        let route = self.realise(n);
        self.paths.insert(n.to_string(), vec![]);
        let vias: Vec<P> = route.vias.iter().map(|v| v.xy).collect();
        let pad_over = pad_overs(&self.pads, n, &vias, self.max_pads).len();
        let (w, vd) = (self.widths[n].0 / 2.0, self.widths[n].1 / 2.0);
        let mut routes = Routes::new();
        routes.insert(n.to_string(), route);
        let bad = check_new_copper(obs, &routes, rules);
        let reasons = bad.get(n).cloned().unwrap_or_default();
        let mut viol: Vec<Value> = vec![];
        let mut other = 0usize;
        // every foreign item inside the rule clearance of the path (deduplicated): the blockers of this net
        let mut blk: BTreeMap<String, Value> = BTreeMap::new();
        for why in &reasons {
            let (s, li, half) = match why {
                Reason::Fixed { layer, a, b, .. } => (Shape::seg(*a, *b), obs.layer_index(layer), w),
                Reason::FixedVia { xy, .. } => (Shape::Point(*xy), None, vd),
                _ => {
                    other += 1;
                    continue;
                }
            };
            let all = gaps(obs, rules, n, &s, li, half, self.g.p);
            for v in &all {
                let key = format!("{}|{}|{}", v["kind"].as_str().unwrap_or(""), v["refd"].as_str().unwrap_or(""), v["uuid"].as_str().unwrap_or(""));
                let keep = blk.get(&key).map(|o| o["gap_mm"].as_f64() < v["gap_mm"].as_f64()).unwrap_or(true);
                if keep {
                    blk.insert(key, v.clone());
                }
            }
            if let Some(wv) = all.into_iter().max_by(|a, b| a["gap_mm"].as_f64().partial_cmp(&b["gap_mm"].as_f64()).unwrap()) {
                viol.push(wv);
            }
        }
        let worst_v = viol.iter().max_by(|a, b| a["gap_mm"].as_f64().partial_cmp(&b["gap_mm"].as_f64()).unwrap()).cloned();
        let worst = worst_v.as_ref().and_then(|v| v["gap_mm"].as_f64()).unwrap_or(0.0);
        json!({"connects": true, "exact_legal": reasons.is_empty() && pad_over == 0, "exact_violations": viol.len(),
               "other_reasons": other, "pad_via_over": pad_over, "track_vias": n_track_vias, "worst_gap_mm": worst,
               "worst": worst_v, "blockers": blk.into_values().collect::<Vec<_>>(),
               "violations": viol.into_iter().take(6).collect::<Vec<_>>()})
    }

    /// FreeCopper probe (`--rip blockers`, DESIGN-AUTOROUTER section 13): connect `n` on `pads_grid` (the masks with
    /// every selected net's existing tracks and vias freed; pads, zone-net copper, edges and keepouts stay), realise the
    /// path and check it exactly against the real obstacles `obs`. Returns the foreign nets whose existing tracks/vias
    /// the path violates (ripping them makes the path legal), or None when there is no path, the path breaks the per-pad
    /// via cap, the board edge or a keepout, or it violates anything that is not a selected net's track or via
    /// (a pad, a pad hole, zone-net or no-net copper). Masks and paths are restored.
    pub fn free_copper(&mut self, n: &str, pads_grid: &mut super::grid::Grid, obs: &Obstacles, rules: &Rules) -> Option<BTreeSet<String>> {
        self.free_copper_gap(n, pads_grid, obs, rules).map(|x| x.0)
    }

    /// free_copper plus the largest clearance gap (rule - edge distance, mm) to the foreign copper it would rip: the
    /// step-5 question of how far a shove would have to push.
    pub fn free_copper_gap(&mut self, n: &str, pads_grid: &mut super::grid::Grid, obs: &Obstacles, rules: &Rules) -> Option<(BTreeSet<String>, f64)> {
        let k = self.g.cls_of[n];
        std::mem::swap(&mut self.g.mask[k], &mut pads_grid.mask[k]);
        std::mem::swap(&mut self.g.vmask[k], &mut pads_grid.vmask[k]);
        // window search first (as route_net), the whole grid only when the window finds nothing
        let paths = self.connect_paths(n, false).or_else(|| self.connect_paths(n, true));
        std::mem::swap(&mut self.g.mask[k], &mut pads_grid.mask[k]);
        std::mem::swap(&mut self.g.vmask[k], &mut pads_grid.vmask[k]);
        let paths = paths?;
        let old = self.paths.insert(n.to_string(), paths).unwrap_or_default();
        let route = self.realise(n);
        self.paths.insert(n.to_string(), old);
        let vias: Vec<P> = route.vias.iter().map(|v| v.xy).collect();
        if !pad_overs(&self.pads, n, &vias, self.max_pads).is_empty() {
            return None;
        }
        let ripable = |it: &crate::obstacles::Item| {
            !it.net.is_empty() && self.g.ni.contains_key(&it.net) && it.refd != "zone" && (matches!(it.kind, Kind::Track | Kind::Via) || (it.kind == Kind::Hole && it.refd.is_empty()))
        };
        let mut nets = BTreeSet::new();
        let mut gap = 0.0f64;
        let mut note = |it: &crate::obstacles::Item, s: &Shape, half: f64, hole: bool| {
            let req = if hole || it.kind == Kind::Hole { rules.hole_clearance } else { rules.clr(n, &it.net) };
            gap = gap.max(req - (s.distance(&it.shape) - it.r - half));
        };
        for sg in &route.segs {
            let l = obs.layer_index(&sg.layer)?;
            let sh = Shape::seg(sg.a, sg.b);
            if !obs.edge_ok(&sh, sg.w / 2.0) || !obs.keepout_ok(&sh, sg.w / 2.0, Some(&sg.layer), "track") {
                return None;
            }
            for it in obs.copper_conflicts(&sh, sg.w / 2.0, n, l, rules, None, false) {
                if !ripable(it) {
                    return None;
                }
                note(it, &sh, sg.w / 2.0, false);
                nets.insert(it.net.clone());
            }
        }
        let all: Vec<usize> = (0..obs.layers.len()).collect();
        for v in &route.vias {
            let sh = Shape::Point(v.xy);
            if !obs.edge_ok(&sh, v.d / 2.0) || !all.iter().all(|&l| obs.keepout_ok(&sh, v.d / 2.0, Some(&obs.layers[l]), "via")) {
                return None;
            }
            let mut hit: Vec<&crate::obstacles::Item> = vec![];
            for &l in &all {
                hit.extend(obs.copper_conflicts(&sh, v.d / 2.0, n, l, rules, None, false));
            }
            hit.extend(obs.hole_conflicts(v.xy, v.drill / 2.0, n, &all));
            for it in hit {
                if !ripable(it) {
                    return None;
                }
                note(it, &sh, v.d / 2.0, false);
                nets.insert(it.net.clone());
            }
        }
        Some((nets, (gap * 1e4).round() / 1e4))
    }

    /// Reason class of a net whose route_net failed. The first counterfactual that connects names the cause:
    /// terminal_no_usable_cell, window_limited, forbid_masks_terminal, foreign_clearance_kernel,
    /// block_edge_keepout_multi_owner; no_path_full_grid when even freeing all static cells does not connect.
    /// The via cap is not a PathFinder constraint (only ACO and legal() enforce it), so no class names it.
    pub fn classify_failed(&mut self, n: &str) -> &'static str {
        if self.comps.get(n).map(|c| c.len()).unwrap_or(0) < 2 {
            return "terminal_no_usable_cell";
        }
        if self.probe(n, Mode::AsRouted, true) {
            return "window_limited";
        }
        if self.probe(n, Mode::NoForbid, true) {
            return "forbid_masks_terminal";
        }
        if self.probe(n, Mode::FreeForeign, true) {
            return "foreign_clearance_kernel";
        }
        if self.probe(n, Mode::FreeBlock, true) {
            return "block_edge_keepout_multi_owner";
        }
        "no_path_full_grid"
    }
}

impl Router {
    /// Static one-net probe with the exact check: connect `n` on the masks as they are (forbid applied, window search
    /// then the whole grid), realise, check exactly against `obs` and the per-pad via cap; a violation feeds the
    /// forbid cells (as `feedback`) and the probe repeats, at most `tries` times. Returns (connects on the masks,
    /// exact-legal route). Masks are restored; the net's forbid cells from the probe are removed again.
    pub fn probe_exact(&mut self, n: &str, obs: &Obstacles, rules: &Rules, tries: usize) -> (bool, Option<crate::obstacles::NetRoute>) {
        let (f0, v0) = (self.forbid.get(n).cloned(), self.forbid_v.get(n).cloned());
        let mut connects = false;
        let mut out = None;
        for _ in 0..tries.max(1) {
            let saved = self.mask_mode(n, Mode::AsRouted);
            let paths = self.connect_paths(n, false).or_else(|| self.connect_paths(n, true));
            self.mask_restore(n, saved);
            let Some(paths) = paths else { break };
            connects = true;
            let old = self.paths.insert(n.to_string(), paths).unwrap_or_default();
            let route = self.realise(n);
            self.paths.insert(n.to_string(), old);
            let vias: Vec<P> = route.vias.iter().map(|v| v.xy).collect();
            let over = pad_overs(&self.pads, n, &vias, self.max_pads);
            let mut routes = Routes::new();
            routes.insert(n.to_string(), route);
            let mut bad = check_new_copper(obs, &routes, rules);
            if !over.is_empty() {
                bad.entry(n.to_string()).or_default().extend(over.into_iter().map(|(pad, vias)| Reason::PadVias { pad, vias }));
            }
            if bad.is_empty() {
                out = routes.remove(n);
                break;
            }
            self.feedback(&bad);
        }
        match f0 {
            Some(f) => self.forbid.insert(n.to_string(), f),
            None => self.forbid.remove(n),
        };
        match v0 {
            Some(f) => self.forbid_v.insert(n.to_string(), f),
            None => self.forbid_v.remove(n),
        };
        (connects, out)
    }

    /// Cells reachable from `src` on the masks of `n`'s class (8 neighbours, via moves where a via fits), at most
    /// `cap`: (count, hit the cap). A component whose flood stays under the cap is walled in.
    pub fn flood(&self, n: &str, src: &[usize], cap: usize) -> (usize, bool) {
        match self.flood_set(n, src, cap) {
            Some(s) => (s.len(), false),
            None => (cap, true),
        }
    }

    /// The flood itself when it stays under `cap` cells (the walled-in area of `src`), None when it reaches the cap.
    pub fn flood_set(&self, n: &str, src: &[usize], cap: usize) -> Option<HashSet<usize>> {
        let k = self.g.cls_of[n];
        let ni = self.g.ni[n];
        let (mask, vmask) = (&self.g.mask[k], &self.g.vmask[k]);
        let ok = |v: i32| v == FREE || v == ni;
        let (ny, nx, nl) = (self.g.ny as i64, self.g.nx as i64, self.g.l);
        let plane = self.g.ny * self.g.nx;
        let mut seen: HashSet<usize> = src.iter().cloned().collect();
        let mut q: std::collections::VecDeque<usize> = src.iter().cloned().collect();
        while let Some(u) = q.pop_front() {
            if seen.len() >= cap {
                return None;
            }
            let (l, y, x) = self.g.unflat(u);
            for dy in -1i64..=1 {
                for dx in -1i64..=1 {
                    let (yy, xx) = (y as i64 + dy, x as i64 + dx);
                    if (dy == 0 && dx == 0) || yy < 0 || xx < 0 || yy >= ny || xx >= nx {
                        continue;
                    }
                    let v = self.g.flat(l, yy as usize, xx as usize);
                    if ok(mask[v]) && seen.insert(v) {
                        q.push_back(v);
                    }
                }
            }
            let c = u % plane;
            if ok(vmask[c]) {
                for ll in [l.wrapping_sub(1), l + 1] {
                    if ll < nl {
                        let v = ll * plane + c;
                        if ok(mask[v]) && seen.insert(v) {
                            q.push_back(v);
                        }
                    }
                }
            }
        }
        Some(seen)
    }
}

/// Step 0 of section 15 (`kopt-rs diagnose-regions`): no routing, nothing changed. Per signal net that is not
/// connected on the board: class width / via, whether it connects statically (one net alone on the masks of the
/// board as it is), which terminal components are walled in and whether they lie in a config region; then the same
/// probe with the region rules of `cfg` (region width / via inside the region) and with `region_alt` as the region
/// via, each realised and checked exactly. Plus `place::fanout_report` for the unconnected zone-net pads.
#[allow(clippy::too_many_arguments)]
pub fn region_report(m: &Model, cfg: &crate::config::Config, o: &super::general::RouteOpts, layers: &[String], region_alt: (f64, f64), alts: &[(f64, f64)], po: &crate::place::PlaceOpts, maze_cap: f64) -> Value {
    use super::general::select_nets;
    let t0 = Instant::now();
    let rules0 = Rules::new(m, &crate::config::Config::default());
    let rules_r = Rules::new(m, cfg);
    let mut rules_a = rules_r.clone();
    for r in rules_a.regions.iter_mut() {
        if r.via.is_some() {
            r.via = Some(region_alt);
        }
    }
    let sel = select_nets(m, o);
    let obs = Obstacles::new(m, &rules0, &|_| false, true);
    let mut r0 = Router::new(m, &rules0, &obs, &sel, layers, o, m.outline_bbox);
    let mut rr = Router::new(m, &rules_r, &obs, &sel, layers, o, m.outline_bbox);
    let mut ra = Router::new(m, &rules_a, &obs, &sel, layers, o, m.outline_bbox);
    let in_reg = |r: &Router, f: usize, n: &str| {
        let (_, y, x) = r.g.unflat(f);
        let p = r.g.xy(y, x);
        rules_r.region_at(n, p.0, p.1, None).is_some()
    };
    let mut nets: BTreeMap<String, Value> = BTreeMap::new();
    let mut c: BTreeMap<&str, usize> = BTreeMap::new();
    let mut cc: BTreeMap<&str, usize> = BTreeMap::new();
    let mut by_class: BTreeMap<String, usize> = BTreeMap::new();
    let cap = 20_000;
    for n in r0.nets.clone() {
        let conns = r0.ncomp0[&n];
        let mut add = |k: &'static str| {
            *c.entry(k).or_default() += 1;
            *cc.entry(k).or_default() += conns;
        };
        add("unconnected");
        let (w, vd, vdr) = r0.widths[&n];
        let unusable = r0.comps[&n].len() < conns + 1;
        let static0 = !unusable && (r0.probe(&n, Mode::AsRouted, false) || r0.probe(&n, Mode::AsRouted, true));
        let mut rec = json!({"net_class": m.nets.get(&n).map(|x| x.class.clone()), "width": w, "via": [vd, vdr], "connections": conns,
                             "static_class_rules": static0, "terminal_without_usable_cell": unusable});
        if static0 {
            add("static_ok_class_rules");
            let (_, legal) = r0.probe_exact(&n, &obs, &rules0, 6);
            if legal.is_some() {
                add("static_ok_class_rules_exact_legal");
            }
            rec["class_rules_exact_legal"] = json!(legal.is_some());
        } else {
            add("static_fail_class_rules");
            *by_class.entry(format!("{} w{} via{}/{}", m.nets.get(&n).map(|x| x.class.as_str()).unwrap_or("?"), w, vd, vdr)).or_default() += 1;
            // walled-in terminal components and whether they lie in a region
            let comps = r0.comps[&n].clone();
            let mut walled = 0;
            let mut walled_reg = 0;
            for comp in &comps {
                let (_, open) = r0.flood(&n, comp, cap);
                if !open {
                    walled += 1;
                    if comp.iter().any(|&f| in_reg(&r0, f, &n)) {
                        walled_reg += 1;
                    }
                }
            }
            let reg_term = unusable && m.footprints.iter().flat_map(|f| f.pads.iter()).any(|p| p.net == n && rules_r.region_at(&n, p.x, p.y, None).is_some());
            rec["walled_components"] = json!(walled);
            rec["walled_in_region"] = json!(walled_reg);
            let failing_in_region = walled_reg > 0 || reg_term;
            rec["failing_terminal_in_region"] = json!(failing_in_region);
            if failing_in_region {
                add("fail_terminal_in_region");
            } else if walled > 0 || unusable {
                add("fail_terminal_walled_outside_region");
            } else {
                add("fail_no_walled_terminal");
            }
            for (tag, r, rules, k_conn, k_legal) in [("region", &mut rr, &rules_r, "region_rules_connects", "region_rules_exact_legal"), ("region_alt", &mut ra, &rules_a, "region_alt_connects", "region_alt_exact_legal")] {
                if !r.ncomp0.contains_key(&n) || r.comps[&n].len() < r.ncomp0[&n] + 1 {
                    rec[tag] = json!({"connects": false, "terminal_without_usable_cell": true});
                    continue;
                }
                let (connects, legal) = r.probe_exact(&n, &obs, rules, 6);
                if connects {
                    add(k_conn);
                }
                let mut e = json!({"connects": connects, "exact_legal": legal.is_some()});
                if let Some(rt) = &legal {
                    add(k_legal);
                    if failing_in_region {
                        add(if tag == "region" { "region_rules_exact_legal_and_terminal_in_region" } else { "region_alt_exact_legal_and_terminal_in_region" });
                    }
                    let narrow = rt.segs.iter().filter(|s| s.w < w - 1e-9).count();
                    let small = rt.vias.iter().filter(|v| v.d < vd - 1e-9).count();
                    e["segs"] = json!(rt.segs.len());
                    e["narrow_segs"] = json!(narrow);
                    e["vias"] = json!(rt.vias.len());
                    e["region_vias"] = json!(small);
                }
                rec[tag] = e;
            }
        }
        nets.insert(n, rec);
    }
    let t_sig = t0.elapsed().as_secs_f64();
    let fan = crate::place::fanout_report(m, &rules_r, po, alts, region_alt, &sel, maze_cap);
    json!({
        "signal": {"nets": c, "connections": cc, "static_fail_by_class": by_class, "walled_cap_cells": cap,
                   "grid": {"nx": r0.g.nx, "ny": r0.g.ny, "pitch": r0.g.p, "classes": r0.g.classes.len(), "classes_region": rr.g.classes.len()}},
        "regions": rules_r.regions.iter().enumerate().map(|(i, r)| json!({"name": r.name, "width": rules_r.region_width(i), "via": rules_r.region_via(i), "vip": r.vip, "rects": rules_r.region_rects(i)})).collect::<Vec<_>>(),
        "region_alt_via": [region_alt.0, region_alt.1],
        "zone": fan,
        "signal_nets": nets,
        "time_s": {"signal": (t_sig * 10.0).round() / 10.0, "total": (t0.elapsed().as_secs_f64() * 10.0).round() / 10.0},
    })
}

/// Every foreign obstacle that shape `s` (half-width `half`, mm) violates on layer `li` (None: any layer), with the
/// gap = rule clearance - edge-to-edge distance (> 0). `uuid` is the board uuid of a track/via (pads: None).
fn gaps(obs: &Obstacles, rules: &Rules, n: &str, s: &Shape, li: Option<usize>, half: f64, p: f64) -> Vec<Value> {
    let mut out = vec![];
    for it in &obs.items {
        if it.net == n {
            continue;
        }
        if let Some(l) = li {
            if !(it.layer == Some(l) || it.layer.is_none()) {
                continue;
            }
        }
        let d = s.distance(&it.shape) - it.r - half;
        let req = rules.clr(n, &it.net);
        let gap = req - d;
        if gap > 0.0 {
            let r = it.r + half + req;
            let sag = (r * r + p * p / 2.0).sqrt() - r;
            let uuid = if matches!(it.kind, Kind::Track | Kind::Via) || (it.kind == Kind::Hole && it.refd.is_empty()) { it.tag.clone() } else { None };
            let c = it.shape.centroid();
            out.push(json!({"kind": format!("{:?}", it.kind), "other_net": it.net, "refd": it.refd, "uuid": uuid, "pad": if it.kind == Kind::Pad { it.tag.clone() } else { None },
                "at": [(c.0 * 1e4).round() / 1e4, (c.1 * 1e4).round() / 1e4],
                "edge_dist_mm": (d * 1e4).round() / 1e4, "required_mm": req, "gap_mm": (gap * 1e4).round() / 1e4,
                "grid_sag_mm": (sag * 1e4).round() / 1e4, "grid_cell_mm": p}));
        }
    }
    out
}

/// Record of one net for diagnose.json.
pub fn net_record(r: &Router, obs: &Obstacles, m: &Model, n: &str, cls: &str, it: usize) -> Value {
    let refds: BTreeSet<&str> = obs.items.iter().filter(|i| i.net == n && i.kind == Kind::Pad).map(|i| i.refd.as_str()).collect();
    let pads = obs.items.iter().filter(|i| i.net == n && i.kind == Kind::Pad).count();
    json!({
        "class": cls,
        "first_iter": it,
        "net_class": m.nets.get(n).map(|x| x.class.clone()),
        "pad_count": pads,
        "pad_refds": refds,
        "components": r.ncomp0.get(n).map(|x| x + 1),
        "usable_components": r.comps.get(n).map(|c| c.len()),
        "unusable_refds": r.unusable_refd.get(n),
    })
}

/// Accumulated diagnostics of one route() call.
#[derive(Default)]
pub struct Diag {
    pub nets: BTreeMap<String, Value>,
    pub iters: Vec<Value>,
    pub t: BTreeMap<String, f64>,
}

impl Diag {
    pub fn add_time(&mut self, key: &str, since: Instant) {
        *self.t.entry(key.to_string()).or_default() += since.elapsed().as_secs_f64();
    }

    pub fn to_json(&self) -> Value {
        let mut classes: BTreeMap<String, usize> = BTreeMap::new();
        for v in self.nets.values() {
            *classes.entry(v["class"].as_str().unwrap_or("").to_string()).or_default() += 1;
        }
        let t: BTreeMap<&String, f64> = self.t.iter().map(|(k, v)| (k, (v * 1000.0).round() / 1000.0)).collect();
        // E5 summary over the nets that have it: connects, exact legal, and where the violations sit
        let (mut conn, mut legal, mut illegal, mut within_sag, mut beyond) = (0, 0, 0, 0, 0);
        let mut worst_all = 0.0f64;
        for v in self.nets.values() {
            let Some(e) = v.get("e5") else { continue };
            if e["connects"] != json!(true) {
                continue;
            }
            conn += 1;
            if e["exact_legal"] == json!(true) {
                legal += 1;
                continue;
            }
            illegal += 1;
            let w = e["worst_gap_mm"].as_f64().unwrap_or(0.0);
            worst_all = worst_all.max(w);
            // a gap no larger than the grid's own over-mark (sag + one cell) is kernel conservatism, not a real wall
            let sag_cell = e["violations"].as_array().and_then(|a| a.first()).map(|x| x["grid_sag_mm"].as_f64().unwrap_or(0.0) + x["grid_cell_mm"].as_f64().unwrap_or(0.0)).unwrap_or(0.0);
            if w <= sag_cell {
                within_sag += 1;
            } else {
                beyond += 1;
            }
        }
        let e5 = json!({"connects": conn, "exact_legal": legal, "illegal": illegal, "illegal_gap_within_grid_sag_plus_cell": within_sag, "illegal_gap_beyond_grid_sag_plus_cell": beyond, "worst_gap_mm": worst_all});
        json!({"reason_classes": classes, "e5_summary": e5, "nets": self.nets, "iterations": self.iters, "timing_s": t})
    }
}

/// Conflict-graph statistics of one iteration, and the effect of the greedy legalizer computed on the side
/// (`mis_legal` = legal nets when the greedy drop set is used; not applied, unless the legalizer is `mis`).
pub fn iter_stats(r: &Router, obs: &Obstacles, rules: &Rules, conf: &BTreeSet<String>, edges: &BTreeSet<(String, String)>, drop_all_legal: usize, bad: &BTreeMap<String, Vec<Reason>>, t: &mut BTreeMap<String, f64>) -> Value {
    let mut adj: BTreeMap<&str, BTreeSet<&str>> = BTreeMap::new();
    for (a, b) in edges {
        adj.entry(a.as_str()).or_default().insert(b.as_str());
        adj.entry(b.as_str()).or_default().insert(a.as_str());
    }
    let asym = edges.iter().filter(|(a, b)| !conf.contains(a) || !conf.contains(b)).count();
    let mut deg_hist: BTreeMap<usize, usize> = BTreeMap::new();
    for n in conf {
        *deg_hist.entry(adj.get(n.as_str()).map(|s| s.len()).unwrap_or(0)).or_default() += 1;
    }
    let mut seen: BTreeSet<&str> = BTreeSet::new();
    let mut comp_sizes: Vec<usize> = vec![];
    for s in adj.keys() {
        if seen.contains(s) {
            continue;
        }
        let mut stack = vec![*s];
        seen.insert(*s);
        let mut size = 0;
        while let Some(u) = stack.pop() {
            size += 1;
            for &v in adj.get(u).into_iter().flatten() {
                if seen.insert(v) {
                    stack.push(v);
                }
            }
        }
        comp_sizes.push(size);
    }
    comp_sizes.sort_unstable_by(|a, b| b.cmp(a));
    let t0 = Instant::now();
    let ed: Vec<(String, String)> = edges.iter().cloned().collect();
    let dropped = greedy_drop(&ed, &|n: &str| r.ncomp0.get(n).copied().unwrap_or(0));
    let keep: Vec<String> = r.nets.iter().filter(|n| r.routed[*n] && !dropped.contains(*n)).cloned().collect();
    let (rt, _) = r.legal(obs, rules, &keep);
    *t.entry("mis_dry_legal".into()).or_default() += t0.elapsed().as_secs_f64();
    let padvia_nets = bad.values().filter(|v| v.iter().any(|x| matches!(x, Reason::PadVias { .. }))).count();
    json!({
        "conflict_nets": conf.len(),
        "edges": edges.len(),
        "asym_edges": asym,
        "degree_hist": deg_hist,
        "max_degree": adj.values().map(|s| s.len()).max().unwrap_or(0),
        "graph_components": comp_sizes.len(),
        "largest_component": comp_sizes.first().copied().unwrap_or(0),
        "mis_dropped": dropped.len(),
        "mis_legal": rt.len(),
        "drop_all_legal": drop_all_legal,
        "mis_recovered": rt.len() as i64 - drop_all_legal as i64,
        "padvia_nets": padvia_nets,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::Config;
    use crate::geom::Shape;
    use crate::obstacles::{tests::syn_model, Item, Obstacles};
    use crate::route::general::{RouteOpts, Router};

    fn setup(nets: &[&str], extra: Vec<Item>) -> (Router, Obstacles, Rules, Model) {
        let m = syn_model();
        let rules = Rules::new(&m, &Config::default());
        let mut obs = Obstacles::new(&m, &rules, &|_| false, true);
        if !extra.is_empty() {
            obs.add(extra);
        }
        let layers = m.layer_names();
        let nets: Vec<String> = nets.iter().map(|s| s.to_string()).collect();
        let o = RouteOpts::default();
        let r = Router::new(&m, &rules, &obs, &nets, &layers, &o, m.outline_bbox);
        (r, obs, rules, m)
    }

    #[test]
    fn terminal_without_usable_cell_is_classified() {
        // foreign copper (GND) of radius 4 mm centred on the SIG1 pad at (10.825, 10): every cell the pad or the
        // nearest-cell fallback could use lies inside its clearance, so the component has no usable cell
        let foreign = Item {
            shape: Shape::seg((10.825, 10.0), (10.825, 10.0)),
            r: 4.0,
            net: "GND".into(),
            layer: Some(0),
            kind: Kind::Track,
            refd: String::new(),
            tag: None,
            clr: None,
        };
        let (mut r, obs, rules, m) = setup(&["SIG1"], vec![foreign]);
        assert_eq!(r.unreachable, vec!["SIG1".to_string()]);
        assert!(r.unusable_refd["SIG1"].iter().any(|x| x == "R1"), "unusable refds {:?}", r.unusable_refd);
        assert!(!r.route_net("SIG1"));
        let cls = r.classify_failed("SIG1");
        assert_eq!(cls, "terminal_no_usable_cell");
        let rec = net_record(&r, &obs, &m, "SIG1", cls, 0);
        assert_eq!(rec["usable_components"], json!(1));
        // the probes never leave masks changed
        assert!(!r.route_net("SIG1"));
        let _ = rules;
    }

    #[test]
    fn forbidden_terminal_is_classified_as_forbid() {
        let (mut r, _obs, _rules, _m) = setup(&["SIG1"], vec![]);
        assert!(r.unreachable.is_empty());
        // forbid every terminal cell of SIG1: the start and target are both BLOCK for this net
        let cells: Vec<usize> = r.comps["SIG1"].iter().flatten().cloned().collect();
        r.forbid.insert("SIG1".into(), cells.into_iter().collect());
        assert!(!r.route_net("SIG1"), "forbidden terminals must not route");
        assert_eq!(r.classify_failed("SIG1"), "forbid_masks_terminal");
        // without the forbid the net routes, so the probes did not leave the forbid behind
        r.forbid.clear();
        assert!(r.route_net("SIG1"));
    }
}

#[cfg(test)]
mod region_report_tests {
    use super::*;
    use crate::route::general::region_tests::{bga_cfg, bga_model};
    use crate::route::general::RouteOpts;

    #[test]
    fn step0_counts_on_a_synthetic_bga() {
        let m = bga_model();
        // one signal layer: with B.Cu the class via fits in the centre ball itself (nothing is under it here)
        let layers = vec!["F.Cu".to_string()];
        let o = RouteOpts { pitch: Some(0.05), ..Default::default() };
        let po = crate::place::PlaceOpts { fanout_reach: 1.0, ..Default::default() };
        let rep = region_report(&m, &bga_cfg(), &o, &layers, (0.4, 0.2), &[(0.4, 0.2)], &po, 2.0);
        let s = &rep["signal"]["nets"];
        // SIG: not connected, fails with the class rules, its walled-in terminal is the ball in the region,
        // and it connects exact-legal with the region rules (also with the 0.4/0.2 region via)
        assert_eq!(s["unconnected"], json!(1), "{rep:#}");
        assert_eq!(s["static_fail_class_rules"], json!(1));
        assert_eq!(s["fail_terminal_in_region"], json!(1));
        assert_eq!(s["region_rules_exact_legal"], json!(1));
        assert_eq!(s["region_alt_exact_legal"], json!(1));
        assert_eq!(rep["signal_nets"]["SIG"]["region"]["exact_legal"], json!(true));
        assert!(rep["signal_nets"]["SIG"]["region"]["narrow_segs"].as_u64().unwrap() > 0);
        // GND: the ball (8.4, 8.4) is not on the plane; no class via fits next to it, a region via does, and so does
        // a via in the pad
        let z = &rep["zone"];
        assert_eq!(z["zone_unrouted"]["GND"], json!(1));
        assert_eq!(z["groups_total"], json!(1));
        let me = &z["groups"][0]["methods"];
        assert_eq!(z["groups"][0]["in_region"], json!(true));
        assert!(me.get("stub_region").is_some() && me.get("vip_region").is_some() && me.get("maze_region").is_some(), "{me:#}");
        assert_eq!(z["cascade_plan"]["region/stub_region"], json!(1));
        // nothing was changed: the report is a pure function of the model
        let rep2 = region_report(&m, &bga_cfg(), &o, &layers, (0.4, 0.2), &[(0.4, 0.2)], &po, 2.0);
        assert_eq!(rep["zone"], rep2["zone"]);
        assert_eq!(rep["signal"], rep2["signal"]);
    }
}
