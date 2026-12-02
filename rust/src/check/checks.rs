//! The registered checks (ports of `scripts/final_gate.py`, `scripts/drc_diff.py`, `scripts/kicad_unrouted.py`).
use serde_json::{json, Value};

use super::{Check, CheckResult, Ctx, Status, Which};
use crate::config::{net_match, rx};
use crate::kicad::drc;

/// default `[gate] movable` (final_gate.py `--movable`)
pub const MOVABLE: &str = r"(C|R|L|FB|D|TP)\d+";

pub struct Drc;
impl Check for Drc {
    fn name(&self) -> &'static str {
        "drc"
    }
    fn about(&self) -> &'static str {
        "kicad-cli DRC (zones refilled); with a base: no new violation signature, else errors <= [check.drc] max_errors"
    }
    fn in_all(&self) -> bool {
        true
    }
    fn run(&self, ctx: &Ctx) -> CheckResult {
        let r = match ctx.drc(Which::Board) {
            Ok(r) => r,
            Err(e) => return CheckResult::error(self.name(), &e),
        };
        let mut ignore = ctx.cfg.check.drc.ignore_types.clone();
        ignore.extend(ctx.cfg.gate.allow_drc_types.iter().cloned());
        let sev = r.by_severity();
        let mut m = json!({"errors": sev.get("error").copied().unwrap_or(0), "warnings": sev.get("warning").copied().unwrap_or(0),
            "violations": r.violations.len(), "unconnected": r.unconnected_items.len(), "kicad": r.kicad_version});
        if ctx.base.is_some() {
            let b = match ctx.drc(Which::Base) {
                Ok(b) => b,
                Err(e) => return CheckResult::error(self.name(), &e),
            };
            let all = drc::diff(&b, &r, &ignore);
            let errors = |x: &drc::Report| drc::Report { violations: x.violations.iter().filter(|v| v.severity == "error").cloned().collect(), ..x.clone() };
            let d = if ctx.limits.drc_errors_only { drc::diff(&errors(&b), &errors(&r), &ignore) } else { all.clone() };
            m["new_all_severities"] = json!(all.new);
            m["errors_only"] = json!(ctx.limits.drc_errors_only);
            let bs = b.by_severity();
            m["base_errors"] = json!(bs.get("error").copied().unwrap_or(0));
            m["base_warnings"] = json!(bs.get("warning").copied().unwrap_or(0));
            m["new"] = json!(d.new);
            m["gone"] = json!(d.gone);
            m["net_new"] = json!(d.net_new);
            let s = format!("{} new / {} gone {}violation signatures (net by type +{}{}); {} errors, {} warnings", d.new, d.gone, if ctx.limits.drc_errors_only { "error " } else { "" }, d.net_new,
                if d.capped.is_empty() { String::new() } else { format!(", capped: {}", d.capped.join(",")) }, m["errors"], m["warnings"]);
            return CheckResult::verdict(self.name(), d.new == 0, s, m)
                .with_details(json!({"new_by_type": d.new_by_type, "net_by_type": d.net_by_type, "capped": d.capped, "new_violations": d.new_violations, "types": r.by_type(), "base_types": b.by_type()}));
        }
        let n = r.errors(&ignore);
        let max = ctx.cfg.check.drc.max_errors;
        CheckResult::verdict(self.name(), n <= max, format!("{n} errors (max {max}), {} warnings, {} unconnected", m["warnings"], m["unconnected"]), m)
            .with_details(json!({"types": r.by_type()}))
    }
}

pub struct Parity;
impl Check for Parity {
    fn name(&self) -> &'static str {
        "parity"
    }
    fn about(&self) -> &'static str {
        "schematic parity (kicad-cli pcb drc --schematic-parity); skipped without a schematic next to the board"
    }
    fn in_all(&self) -> bool {
        true
    }
    fn run(&self, ctx: &Ctx) -> CheckResult {
        if !ctx.has_schematic(Which::Board) {
            return CheckResult::new(self.name(), Status::Skip, "no schematic with the board's name next to it", json!({}));
        }
        let r = match ctx.drc(Which::Board) {
            Ok(r) => r,
            Err(e) => return CheckResult::error(self.name(), &e),
        };
        let n = r.schematic_parity.len();
        let types = drc::count_by(&r.schematic_parity, |v| v.kind.clone());
        let mut m = json!({"issues": n});
        if ctx.base.is_some() && ctx.has_schematic(Which::Base) {
            let b = match ctx.drc(Which::Base) {
                Ok(b) => b,
                Err(e) => return CheckResult::error(self.name(), &e),
            };
            let d = drc::diff(&b, &r, &[]);
            m["base_issues"] = json!(b.schematic_parity.len());
            m["new"] = json!(d.parity_new);
            return CheckResult::verdict(self.name(), d.parity_new == 0, format!("{n} parity issues, {} new against the base", d.parity_new), m).with_details(json!({"types": types}));
        }
        let max = ctx.cfg.check.parity.max_issues;
        CheckResult::verdict(self.name(), n <= max, format!("{n} parity issues (max {max})"), m).with_details(json!({"types": types}))
    }
}

pub struct Unrouted;
impl Check for Unrouted {
    fn name(&self) -> &'static str {
        "unrouted"
    }
    fn about(&self) -> &'static str {
        "unrouted connections (KiCad connectivity, zones refilled); <= --max-unrouted / [check.unrouted] max, else <= the base's, else 0"
    }
    fn in_all(&self) -> bool {
        true
    }
    fn run(&self, ctx: &Ctx) -> CheckResult {
        let u = match ctx.unrouted(Which::Board) {
            Ok(u) => u,
            Err(e) => return CheckResult::error(self.name(), &e),
        };
        let n = u["total"].as_u64().unwrap_or(0) as usize;
        let mut m = json!({"unrouted": n, "nets": u.get("nets").cloned().unwrap_or(Value::Null), "source": u["source"]});
        let base = match ctx.base.as_ref() {
            Some(_) => match ctx.unrouted(Which::Base) {
                Ok(b) => Some(b["total"].as_u64().unwrap_or(0) as usize),
                Err(e) => return CheckResult::error(self.name(), &e),
            },
            None => None,
        };
        let (max, why) = match (ctx.limits.max_unrouted, ctx.cfg.check.unrouted.max) {
            (Some(x), _) => (x, "--max-unrouted"),
            (None, Some(x)) => (x, "[check.unrouted] max"),
            _ if ctx.limits.gate => (ctx.cfg.gate.max_unrouted.unwrap_or(0), "[gate] max_unrouted"),
            _ => match (base, ctx.cfg.gate.max_unrouted) {
                (Some(b), _) => (b, "base"),
                (None, Some(x)) => (x, "[gate] max_unrouted"),
                (None, None) => (0, "default"),
            },
        };
        if let Some(b) = base {
            m["base"] = json!(b);
        }
        m["max"] = json!(max);
        let s = format!("{n} unrouted{} (max {max}: {why})", base.map(|b| format!(", base {b}")).unwrap_or_default());
        CheckResult::verdict(self.name(), n <= max, s, m).with_details(u.get("per_net").cloned().unwrap_or(Value::Null))
    }
}

pub struct Reload;
impl Check for Reload {
    fn name(&self) -> &'static str {
        "reload"
    }
    fn about(&self) -> &'static str {
        "the board loads in a fresh pcbnew process"
    }
    fn run(&self, ctx: &Ctx) -> CheckResult {
        if let Err(e) = ctx.kicad.helper() {
            return CheckResult::error(self.name(), &e);
        }
        match ctx.info(Which::Board) {
            Ok(i) => CheckResult::verdict(self.name(), true, format!("loads: {} tracks, {} vias, {} footprints", i["tracks"], i["vias"], i["footprints"].as_object().map(|o| o.len()).unwrap_or(0)), json!({"tracks": i["tracks"], "vias": i["vias"]})),
            Err(e) => CheckResult::verdict(self.name(), false, format!("{e:#}"), json!({})),
        }
    }
}

fn footprints(i: &Value) -> Vec<(String, f64, f64, String, f64)> {
    i["footprints"]
        .as_object()
        .map(|o| o.iter().map(|(r, v)| (r.clone(), v[0].as_f64().unwrap_or(0.0), v[1].as_f64().unwrap_or(0.0), v[2].as_str().unwrap_or("F").to_string(), v[3].as_f64().unwrap_or(0.0))).collect())
        .unwrap_or_default()
}

pub struct Sides;
impl Check for Sides {
    fn name(&self) -> &'static str {
        "sides"
    }
    fn about(&self) -> &'static str {
        "only [gate] bottom_allow parts on the bottom (position file), no footprint changed side against the base"
    }
    fn run(&self, ctx: &Ctx) -> CheckResult {
        let rows = match ctx.pos() {
            Ok(r) => r,
            Err(e) => return CheckResult::error(self.name(), &e),
        };
        let allow = match ctx.cfg.bottom_allow().map(rx).transpose() {
            Ok(a) => a,
            Err(e) => return CheckResult::error(self.name(), &e),
        };
        let mut current = std::collections::BTreeSet::new();
        let mut flipped = vec![];
        if ctx.base.is_some() {
            let (bi, fi) = match (ctx.info(Which::Base), ctx.info(Which::Board)) {
                (Ok(b), Ok(f)) => (b, f),
                (Err(e), _) | (_, Err(e)) => return CheckResult::error(self.name(), &e),
            };
            let base_fp = footprints(&bi);
            if ctx.cfg.gate.bottom_allow_current {
                current.extend(base_fp.iter().filter(|f| f.3 == "B").map(|f| f.0.clone()));
            }
            for f in footprints(&fi) {
                if let Some(b) = base_fp.iter().find(|b| b.0 == f.0) {
                    if b.3 != f.3 {
                        flipped.push(f.0.clone());
                    }
                }
            }
        }
        let bottom: Vec<String> = rows.iter().filter(|r| r.side.starts_with("bot")).map(|r| r.reference.clone()).collect();
        let bad: Vec<&String> = bottom.iter().filter(|r| !current.contains(*r) && !allow.as_ref().map(|a| a.is_match(r)).unwrap_or(false)).collect();
        let ok = !rows.is_empty() && bad.is_empty() && flipped.is_empty();
        let s = format!("{} parts, {} on the bottom, {} not allowed{}", rows.len(), bottom.len(), bad.len(), if flipped.is_empty() { String::new() } else { format!(", {} changed side", flipped.len()) });
        CheckResult::verdict(self.name(), ok, s, json!({"parts": rows.len(), "bottom": bottom.len(), "not_allowed": bad.len(), "changed_side": flipped.len()}))
            .with_details(json!({"bottom": bottom, "not_allowed": bad, "changed_side": flipped, "bottom_allow": ctx.cfg.bottom_allow()}))
    }
}

pub struct Vias;
impl Check for Vias {
    fn name(&self) -> &'static str {
        "vias"
    }
    fn about(&self) -> &'static str {
        "every via is a through via ([gate] through_only, default on)"
    }
    fn run(&self, ctx: &Ctx) -> CheckResult {
        let i = match ctx.info(Which::Board) {
            Ok(i) => i,
            Err(e) => return CheckResult::error(self.name(), &e),
        };
        let kinds = i["via_kinds"].as_object().cloned().unwrap_or_default();
        let other: usize = kinds.iter().filter(|(k, _)| *k != "through").map(|(_, v)| v.as_u64().unwrap_or(0) as usize).sum();
        let m = json!({"vias": i["vias"], "not_through": other});
        if !ctx.cfg.gate.through_only {
            return CheckResult::new(self.name(), Status::Skip, format!("{} vias, {other} not through ([gate] through_only = false)", i["vias"]), m);
        }
        CheckResult::verdict(self.name(), other == 0, format!("{} vias, {other} not through", i["vias"]), m).with_details(json!({"kinds": kinds, "sizes": i["via_sizes"]}))
    }
}

pub struct Moves;
impl Check for Moves {
    fn name(&self) -> &'static str {
        "moves"
    }
    fn about(&self) -> &'static str {
        "every moved footprint matches [gate] movable, stays on top, moves <= [gate] max_move mm, keeps its rotation (needs a base)"
    }
    fn run(&self, ctx: &Ctx) -> CheckResult {
        if ctx.base.is_none() {
            return CheckResult::new(self.name(), Status::Skip, "no base board", json!({}));
        }
        let (bi, fi) = match (ctx.info(Which::Base), ctx.info(Which::Board)) {
            (Ok(b), Ok(f)) => (b, f),
            (Err(e), _) | (_, Err(e)) => return CheckResult::error(self.name(), &e),
        };
        let movable = match rx(ctx.cfg.gate.movable.as_deref().unwrap_or(MOVABLE)) {
            Ok(r) => r,
            Err(e) => return CheckResult::error(self.name(), &e),
        };
        let base = footprints(&bi);
        let (mut moved, mut bad) = (vec![], vec![]);
        for (r, x, y, side, rot) in footprints(&fi) {
            let Some(o) = base.iter().find(|b| b.0 == r) else {
                bad.push(json!({"ref": r, "why": "not on the base board"}));
                continue;
            };
            let d = (x - o.1).hypot(y - o.2);
            if d > 1e-6 || (rot - o.4).abs() > 1e-6 {
                let m = json!({"ref": r, "mm": (d * 1e4).round() / 1e4, "side": side});
                if d > ctx.cfg.gate.max_move + 1e-6 || !net_match(&movable, &r) || side != "F" || (rot - o.4).abs() > 1e-6 {
                    bad.push(m.clone());
                }
                moved.push(m);
            }
        }
        CheckResult::verdict(self.name(), bad.is_empty(), format!("{} moved, {} not allowed", moved.len(), bad.len()), json!({"moved": moved.len(), "not_allowed": bad.len()}))
            .with_details(json!({"moved": moved, "not_allowed": bad}))
    }
}

/// A registered check a later phase implements: `not_implemented`, exit 2.
pub struct Stub {
    pub name: &'static str,
    pub about: &'static str,
    pub phase: &'static str,
}
impl Check for Stub {
    fn name(&self) -> &'static str {
        self.name
    }
    fn about(&self) -> &'static str {
        self.about
    }
    fn run(&self, _ctx: &Ctx) -> CheckResult {
        CheckResult::new(self.name, Status::NotImplemented, format!("not yet implemented ({})", self.phase), json!({}))
    }
}
