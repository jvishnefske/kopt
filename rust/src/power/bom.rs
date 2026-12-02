//! `kopt check bom`: the assembly BOM of a board, offline (port of the rex `tests/test_bom.py` and
//! `tests/test_bom_basic.py`; no network access, ever).
//!
//! Parts come from the schematic (`kicad-cli sch export netlist --format kicadsexpr` of the staged `<stem>.kicad_sch`)
//! and from the staged `.kicad_pcb` footprints (reference, part-number field, side, `dnp` / `exclude_from_bom`
//! attributes). Without a schematic the board's footprints are the only source (verdict 2 is skipped).
//!
//! Fitted = not DNP, not excluded from the BOM, not `exclude` (hand-assembled, on the reference), not `bare`
//! (reference, default `(TP|FID|MH)\d+`) and not `bare_footprint` (footprint `lib:name` or `name`).
//!
//! Verdicts (each in `metrics.verdicts` and `details`; the check fails when one fails):
//! 1. `lcsc_present`: every fitted part has a well-formed number (`number`, default `C\d+`) in `field`;
//! 2. `lcsc_matches_board`: the footprint's field equals the schematic's (when the schematic has one);
//! 3. `top_only`: fitted parts are on the top side (excluded refs may sit on the bottom);
//! 4. `basic_only` (with a `table`): every fitted `basic_only` part's class is `basic_class`, unless an `exceptions`
//!    entry (ref + optional number) accepts it; a number missing from the table fails as "not in table";
//! 5. `stock` (with a table that has a `stock` column): reported per part; fails only below `min_stock`.
//!
//! Without a table, 4 and 5 are `skip` (information, not failures).
use regex::Regex;
use serde_json::{json, Value};
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::path::Path;
use std::process::Command;

use crate::check::{Check, CheckResult, Ctx, Which};
use crate::config::{rx, BomCheckCfg};
use crate::sexpr::{self, S};

/// default `number` pattern (LCSC part numbers)
pub const NUMBER: &str = r"C\d+";
/// default `bare` pattern: test points, fiducials, mounting holes
pub const BARE: &str = r"(TP|FID|MH)\d+";

pub struct Bom;

impl Check for Bom {
    fn name(&self) -> &'static str {
        "bom"
    }
    fn about(&self) -> &'static str {
        "assembly BOM: part numbers, offline class table (basic / extended), stock"
    }
    fn run(&self, ctx: &Ctx) -> CheckResult {
        run(ctx).unwrap_or_else(|e| CheckResult::error(self.name(), &e))
    }
}

fn run(ctx: &Ctx) -> anyhow::Result<CheckResult> {
    let cfg = &ctx.cfg.check.bom;
    let pcb_text = std::fs::read_to_string(&ctx.board).map_err(|e| anyhow::anyhow!("{}: {e}", ctx.board.display()))?;
    let pcb = parse_board(&pcb_text, &cfg.field)?;
    let sch = if ctx.has_schematic(Which::Board) {
        let sch = ctx.board.with_extension("kicad_sch");
        let out = ctx.work.join("bom.net");
        export_netlist(&ctx.kicad.cli()?.path, &sch, &out)?;
        Some(parse_netlist(&std::fs::read_to_string(&out)?, &cfg.field)?)
    } else {
        None
    };
    let table = match &cfg.table {
        Some(t) => {
            let text = std::fs::read_to_string(t).map_err(|e| anyhow::anyhow!("bom table {t}: {e}"))?;
            Some(parse_table(&text).map_err(|e| anyhow::anyhow!("bom table {t}: {e:#}"))?)
        }
        None => None,
    };
    evaluate(cfg, sch.as_deref(), &pcb, table.as_ref())
}

/// `kicad-cli sch export netlist --format kicadsexpr` (only reads the schematic).
pub fn export_netlist(cli: &Path, sch: &Path, out: &Path) -> anyhow::Result<()> {
    let _ = std::fs::remove_file(out);
    let r = Command::new(cli)
        .args(["sch", "export", "netlist", "--format", "kicadsexpr", "--output"])
        .arg(out)
        .arg(sch)
        .output()
        .map_err(|e| anyhow::anyhow!("{}: {e}", cli.display()))?;
    anyhow::ensure!(out.exists(), "kicad-cli sch export netlist of {} wrote nothing (exit {:?}): {}", sch.display(), r.status.code(), String::from_utf8_lossy(&r.stderr));
    Ok(())
}

/// One part, from the schematic netlist or from a board footprint.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Part {
    pub reference: String,
    pub value: String,
    /// `lib:name`
    pub footprint: String,
    /// the part-number field, trimmed ("" when absent)
    pub number: String,
    pub dnp: bool,
    pub exclude_from_bom: bool,
    /// 'F' / 'B' (board footprints only)
    pub side: Option<char>,
}

fn find_all_deep<'a>(s: &'a S, key: &str, out: &mut Vec<&'a S>) {
    if s.head() == Some(key) {
        out.push(s);
        return;
    }
    for c in s.items() {
        if matches!(c, S::List(_)) {
            find_all_deep(c, key, out);
        }
    }
}

fn text_of(s: Option<&S>, i: usize) -> String {
    s.and_then(|x| x.items().get(i)).and_then(|x| x.text()).unwrap_or("").to_string()
}

/// Components of a kicadsexpr netlist (`(export (components (comp (ref ..) (value ..) (footprint ..) (fields (field
/// (name "LCSC") "C1")) (property (name "dnp")) ..)))`).
pub fn parse_netlist(text: &str, field: &str) -> anyhow::Result<Vec<Part>> {
    let top = sexpr::parse(text)?;
    let mut comps = vec![];
    for t in &top {
        find_all_deep(t, "comp", &mut comps);
    }
    let mut v = vec![];
    for c in comps {
        let reference = text_of(c.find("ref"), 1);
        if reference.is_empty() {
            continue;
        }
        let name_of = |x: &S| text_of(x.find("name"), 1);
        let mut number = c
            .find("fields")
            .and_then(|f| f.find_all("field").find(|x| name_of(x) == field))
            .map(|x| x.items().iter().skip(1).find_map(|i| i.text()).unwrap_or("").trim().to_string());
        let props: Vec<&S> = c.find_all("property").collect();
        if number.is_none() {
            number = props.iter().find(|p| name_of(p) == field).map(|p| text_of(p.find("value"), 1).trim().to_string());
        }
        let has = |n: &str| props.iter().any(|p| name_of(p) == n);
        v.push(Part {
            reference,
            value: text_of(c.find("value"), 1),
            footprint: text_of(c.find("footprint"), 1),
            number: number.unwrap_or_default(),
            dnp: has("dnp"),
            exclude_from_bom: has("exclude_from_bom"),
            side: None,
        });
    }
    Ok(v)
}

/// Footprints of a `.kicad_pcb` (KiCad 8+ `(property "Reference" ..)`, older `(fp_text reference ..)`).
pub fn parse_board(text: &str, field: &str) -> anyhow::Result<Vec<Part>> {
    let top = sexpr::parse(text)?;
    let mut v = vec![];
    for fp in top.iter().flat_map(|t| t.find_all("footprint")) {
        let keyed = |head: &str, k: &str| fp.find_all(head).find(|p| p.items().get(1).and_then(|x| x.text()) == Some(k)).map(|p| text_of(Some(p), 2));
        let reference = keyed("property", "Reference").or_else(|| keyed("fp_text", "reference")).unwrap_or_default();
        if reference.is_empty() {
            continue;
        }
        let attr: Vec<&str> = fp.find("attr").map(|a| a.items().iter().skip(1).filter_map(|x| x.text()).collect()).unwrap_or_default();
        let layer = text_of(fp.find("layer"), 1);
        v.push(Part {
            reference,
            value: keyed("property", "Value").or_else(|| keyed("fp_text", "value")).unwrap_or_default(),
            footprint: text_of(Some(fp), 1),
            number: keyed("property", field).unwrap_or_default().trim().to_string(),
            dnp: attr.contains(&"dnp"),
            exclude_from_bom: attr.contains(&"exclude_from_bom"),
            side: Some(if layer.starts_with("B.") { 'B' } else { 'F' }),
        });
    }
    Ok(v)
}

/// One row of the offline class table.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Row {
    pub class: String,
    pub stock: Option<u64>,
    pub mpn: String,
    pub checked: String,
}

/// The offline class table: part number -> row.
#[derive(Clone, Debug, Default)]
pub struct Table {
    pub rows: HashMap<String, Row>,
    pub has_stock: bool,
}

/// RFC 4180-ish CSV (quoted fields, `""` escapes, quoted newlines).
fn csv_rows(text: &str) -> Vec<Vec<String>> {
    let mut rows = vec![];
    let (mut row, mut cur, mut q) = (vec![], String::new(), false);
    let mut it = text.chars().peekable();
    while let Some(c) = it.next() {
        match c {
            '"' if q && it.peek() == Some(&'"') => {
                cur.push('"');
                it.next();
            }
            '"' => q = !q,
            ',' if !q => row.push(std::mem::take(&mut cur)),
            '\r' if !q => {}
            '\n' if !q => {
                row.push(std::mem::take(&mut cur));
                rows.push(std::mem::take(&mut row));
            }
            _ => cur.push(c),
        }
    }
    if !cur.is_empty() || !row.is_empty() {
        row.push(cur);
        rows.push(row);
    }
    rows.retain(|r| !(r.len() == 1 && r[0].trim().is_empty()));
    rows
}

/// Parse the class table (columns `lcsc`, `class`, optionally `stock`, `mpn`, `checked`).
pub fn parse_table(text: &str) -> anyhow::Result<Table> {
    let rows = csv_rows(text.trim_start_matches('\u{feff}'));
    let Some((h, body)) = rows.split_first() else { anyhow::bail!("empty table") };
    let col = |n: &str| h.iter().position(|x| x.trim() == n);
    let (Some(li), Some(ci)) = (col("lcsc"), col("class")) else { anyhow::bail!("needs the columns lcsc and class (has {h:?})") };
    let (si, mi, ki) = (col("stock"), col("mpn"), col("checked"));
    let get = |r: &[String], i: Option<usize>| i.and_then(|i| r.get(i)).map(|s| s.trim().to_string()).unwrap_or_default();
    let mut t = Table { rows: HashMap::new(), has_stock: si.is_some() };
    for r in body {
        let code = get(r, Some(li));
        if code.is_empty() {
            continue;
        }
        let stock = get(r, si);
        let stock = if stock.is_empty() { None } else { Some(stock.parse::<u64>().map_err(|_| anyhow::anyhow!("{code}: stock {stock:?} is not a number"))?) };
        t.rows.insert(code, Row { class: get(r, Some(ci)), stock, mpn: get(r, mi), checked: get(r, ki) });
    }
    Ok(t)
}

/// Natural order of references (`C2` < `C10`).
fn ref_key(r: &str) -> (String, u64, String) {
    let p: String = r.chars().take_while(|c| !c.is_ascii_digit()).collect();
    let n: String = r[p.len()..].chars().take_while(|c| c.is_ascii_digit()).collect();
    (p.clone(), n.parse().unwrap_or(0), r[p.len() + n.len()..].to_string())
}

struct Rules {
    number: Regex,
    exclude: Option<Regex>,
    bare: Regex,
    bare_fp: Option<Regex>,
    basic_only: Option<Regex>,
}

impl Rules {
    fn new(cfg: &BomCheckCfg) -> anyhow::Result<Rules> {
        let o = |p: &Option<String>| p.as_deref().map(rx).transpose();
        Ok(Rules {
            number: rx(cfg.number.as_deref().unwrap_or(NUMBER))?,
            exclude: o(&cfg.exclude)?,
            bare: rx(cfg.bare.as_deref().unwrap_or(BARE))?,
            bare_fp: o(&cfg.bare_footprint)?,
            basic_only: o(&cfg.basic_only)?,
        })
    }
    fn excluded(&self, r: &str) -> bool {
        self.exclude.as_ref().is_some_and(|x| x.is_match(r))
    }
    /// why a part is not fitted (None: fitted)
    fn not_fitted(&self, p: &Part) -> Option<&'static str> {
        let short = p.footprint.rsplit(':').next().unwrap_or("");
        if p.dnp {
            Some("dnp")
        } else if p.exclude_from_bom {
            Some("exclude_from_bom")
        } else if self.excluded(&p.reference) {
            Some("excluded")
        } else if self.bare.is_match(&p.reference) || self.bare_fp.as_ref().is_some_and(|x| x.is_match(&p.footprint) || x.is_match(short)) {
            Some("bare")
        } else {
            None
        }
    }
}

fn st(ok: bool) -> &'static str {
    if ok {
        "pass"
    } else {
        "fail"
    }
}

/// The verdicts on parsed inputs (`sch`: the schematic's parts, None without a schematic).
pub fn evaluate(cfg: &BomCheckCfg, sch: Option<&[Part]>, pcb: &[Part], table: Option<&Table>) -> anyhow::Result<CheckResult> {
    let rules = Rules::new(cfg)?;
    let source: &[Part] = sch.unwrap_or(pcb);
    let board: BTreeMap<&str, &Part> = pcb.iter().map(|p| (p.reference.as_str(), p)).collect();
    let mut parts: Vec<&Part> = source.iter().collect();
    parts.sort_by_key(|p| ref_key(&p.reference));
    parts.dedup_by(|a, b| a.reference == b.reference);
    let mut not_fitted: BTreeMap<&str, usize> = BTreeMap::new();
    let mut fitted: Vec<&Part> = vec![];
    for p in &parts {
        match rules.not_fitted(p) {
            Some(why) => *not_fitted.entry(why).or_default() += 1,
            None => fitted.push(p),
        }
    }
    let item = |p: &Part| json!({"ref": p.reference, "value": p.value, "lcsc": p.number, "footprint": p.footprint.rsplit(':').next().unwrap_or("")});

    // 1. well-formed number
    let missing: Vec<Value> = fitted.iter().filter(|p| !rules.number.is_match(&p.number)).map(|p| item(p)).collect();

    // 2. board field == schematic field
    let (mut mismatch, mut not_on_board) = (vec![], vec![]);
    if sch.is_some() {
        for p in fitted.iter().filter(|p| !p.number.is_empty()) {
            match board.get(p.reference.as_str()) {
                None => not_on_board.push(p.reference.clone()),
                Some(b) if b.number != p.number => mismatch.push(json!({"ref": p.reference, "value": p.value, "schematic": p.number, "board": b.number})),
                Some(_) => {}
            }
        }
    }

    // 3. fitted parts on the top side
    let bottom: Vec<Value> = fitted.iter().filter(|p| board.get(p.reference.as_str()).and_then(|b| b.side) == Some('B')).map(|p| item(p)).collect();
    let bottom_excluded: Vec<&str> = board.values().filter(|b| b.side == Some('B') && rules.excluded(&b.reference)).map(|b| b.reference.as_str()).collect();

    // 4. / 5. class and stock from the offline table
    let excepted = |p: &Part| cfg.exceptions.iter().position(|e| e.reference == p.reference && e.lcsc.as_ref().is_none_or(|l| l.trim() == p.number));
    let mut used_exc = BTreeSet::new();
    let (mut not_basic, mut not_in_table, mut extended, mut low_stock, mut accepted) = (vec![], vec![], vec![], vec![], vec![]);
    let mut unknown = BTreeSet::new();
    let mut classes: BTreeMap<String, usize> = BTreeMap::new();
    let mut checked: BTreeSet<String> = BTreeSet::new();
    let mut min_stock_seen: Option<(u64, String)> = None;
    let mut basic_checked = 0usize;
    if let Some(t) = table {
        for p in &fitted {
            let row = t.rows.get(&p.number);
            let mut it = item(p);
            if let Some(r) = row {
                it["class"] = json!(r.class);
                it["stock"] = json!(r.stock);
                it["mpn"] = json!(r.mpn);
                it["checked"] = json!(r.checked);
                *classes.entry(r.class.clone()).or_default() += 1;
                if !r.checked.is_empty() {
                    checked.insert(r.checked.clone());
                }
            } else {
                *classes.entry("not_in_table".into()).or_default() += 1;
                if !p.number.is_empty() {
                    unknown.insert(p.number.clone());
                }
            }
            if let Some(i) = excepted(p) {
                used_exc.insert(i);
                it["reason"] = json!(cfg.exceptions[i].reason);
                accepted.push(it);
                continue;
            }
            let basic_rule = rules.basic_only.as_ref().is_some_and(|x| x.is_match(&p.reference));
            basic_checked += usize::from(basic_rule);
            match row {
                None if basic_rule => not_in_table.push(it.clone()),
                Some(r) if r.class != cfg.basic_class => {
                    if basic_rule {
                        not_basic.push(it.clone());
                    } else {
                        extended.push(it.clone());
                    }
                }
                _ => {}
            }
            if let Some(s) = row.and_then(|r| r.stock) {
                if min_stock_seen.as_ref().is_none_or(|(m, _)| s < *m) {
                    min_stock_seen = Some((s, p.reference.clone()));
                }
                if cfg.min_stock.is_some_and(|m| s < m) {
                    low_stock.push(it);
                }
            }
        }
    }
    let unused_exc: Vec<Value> = cfg.exceptions.iter().enumerate().filter(|(i, _)| !used_exc.contains(i)).map(|(_, e)| json!({"ref": e.reference, "lcsc": e.lcsc})).collect();

    let v_class = match table {
        Some(_) if rules.basic_only.is_some() => st(not_basic.is_empty() && not_in_table.is_empty()),
        _ => "skip",
    };
    let v_stock = match table {
        Some(t) if t.has_stock => st(low_stock.is_empty()),
        _ => "skip",
    };
    let v_match = if sch.is_some() { st(mismatch.is_empty()) } else { "skip" };
    let verdicts = [("lcsc_present", st(missing.is_empty())), ("lcsc_matches_board", v_match), ("top_only", st(bottom.is_empty())), ("basic_only", v_class), ("stock", v_stock)];
    let failed: Vec<&str> = verdicts.iter().filter(|(_, v)| *v == "fail").map(|(k, _)| *k).collect();
    let metrics = json!({
        "source": if sch.is_some() { "schematic+board" } else { "board" },
        "parts": parts.len(),
        "fitted": fitted.len(),
        "not_fitted": not_fitted,
        "lcsc_missing": missing.len(),
        "mismatch": mismatch.len(),
        "not_on_board": not_on_board.len(),
        "bottom": bottom.len(),
        "basic_checked": basic_checked,
        "not_basic": not_basic.len(),
        "not_in_table": not_in_table.len(),
        "extended_other": extended.len(),
        "unknown_codes": unknown.len(),
        "accepted": accepted.len(),
        "low_stock": low_stock.len(),
        "min_stock": cfg.min_stock,
        "min_stock_seen": min_stock_seen.as_ref().map(|m| m.0),
        "classes": classes,
        "unique_codes": fitted.iter().map(|p| p.number.as_str()).filter(|s| !s.is_empty()).collect::<BTreeSet<_>>().len(),
        "verdicts": verdicts.iter().map(|(k, v)| (k.to_string(), json!(v))).collect::<serde_json::Map<_, _>>(),
    });

    let mut s = format!("{} fitted of {} parts{}", fitted.len(), parts.len(), if sch.is_some() { "" } else { " (no schematic: board footprints only)" });
    if failed.is_empty() {
        s += &format!("; LCSC ok{}, top side only", if sch.is_some() { ", board = schematic" } else { "" });
        match (table, v_class) {
            (None, _) => s += ", no class table (class / stock not checked)",
            (Some(_), "pass") => s += &format!(", {basic_checked} basic-only parts {}", cfg.basic_class),
            _ => {}
        }
        match (v_stock, &min_stock_seen) {
            ("pass", Some((n, r))) => s += &format!(", stock ok (lowest {n}, {r})"),
            ("skip", _) if table.is_some() => s += ", no stock column",
            _ => {}
        }
    } else {
        let mut f = vec![];
        let mut add = |n: usize, what: String| {
            if n > 0 {
                f.push(format!("{n} {what}"));
            }
        };
        add(missing.len(), format!("without a well-formed {}", cfg.field));
        add(mismatch.len(), "board != schematic".into());
        add(bottom.len(), "fitted on the bottom".into());
        add(not_basic.len(), format!("not {}", cfg.basic_class));
        add(not_in_table.len(), "not in the table".into());
        add(low_stock.len(), format!("below stock {}", cfg.min_stock.unwrap_or(0)));
        s += &format!("; FAIL {}: {}", failed.join(","), f.join("; "));
    }
    let details = json!({
        "lcsc_missing": missing,
        "mismatch": mismatch,
        "not_on_board": not_on_board,
        "bottom": bottom,
        "bottom_excluded": bottom_excluded,
        "not_basic": not_basic,
        "not_in_table": not_in_table,
        "extended_other": extended,
        "unknown_codes": unknown,
        "accepted": accepted,
        "unused_exceptions": unused_exc,
        "low_stock": low_stock,
        "min_stock_seen": min_stock_seen.map(|(s, r)| json!({"ref": r, "stock": s})),
        "table_checked": checked,
    });
    Ok(CheckResult::verdict("bom", failed.is_empty(), s, metrics).with_details(details))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::check::Status;
    use crate::config::BomException;

    const NET: &str = r#"(export (version "E")
  (components
    (comp (ref "R1") (value "10k") (footprint "Resistor_SMD:R_0402_1005Metric")
      (fields (field (name "LCSC") "C25744") (field (name "Datasheet")))
      (libsource (lib "Device") (part "R")) (property (name "LCSC") (value "C25744")))
    (comp (ref "C1") (value "100n") (footprint "Capacitor_SMD:C_0402_1005Metric")
      (fields (field (name "LCSC") "C1525")))
    (comp (ref "D1") (value "LED") (footprint "LED_SMD:LED_0603")
      (fields (field (name "LCSC") "C99999")))
    (comp (ref "U3") (value "TPS5430") (footprint "Package_SO:SOIC-8")
      (fields (field (name "LCSC") "C9864")))
    (comp (ref "R2") (value "1k") (footprint "Resistor_SMD:R_0402_1005Metric")
      (fields (field (name "LCSC") "")) (property (name "dnp")))
    (comp (ref "U1") (value "iMX6") (footprint "BGA:BGA624") (fields (field (name "Datasheet"))))
    (comp (ref "TP1") (value "TP") (footprint "TestPoint:TP_1mm") (fields))
    (comp (ref "J3") (value "TC2050") (footprint "Connector:Tag-Connect_TC2050") (fields))
    (comp (ref "R3") (value "0R") (footprint "Resistor_SMD:R_0402_1005Metric")
      (fields (field (name "LCSC") "C17168")) (property (name "exclude_from_bom"))))
  (nets))"#;

    fn fp(r: &str, lib: &str, layer: &str, lcsc: Option<&str>, attr: &str) -> String {
        format!(
            "(footprint \"{lib}\" (layer \"{layer}\") (at 0 0) (property \"Reference\" \"{r}\" (at 0 0 0) (layer \"F.Fab\")) (property \"Value\" \"v\"){} (attr {attr}))\n",
            lcsc.map(|l| format!(" (property \"LCSC\" \"{l}\" (at 0 0 0) (hide yes))")).unwrap_or_default()
        )
    }

    fn pcb_text(over: &[(&str, &'static str, Option<&'static str>)]) -> String {
        let mut base = vec![
            ("R1", "Resistor_SMD:R_0402_1005Metric", "F.Cu", Some("C25744"), "smd"),
            ("C1", "Capacitor_SMD:C_0402_1005Metric", "F.Cu", Some("C1525"), "smd"),
            ("D1", "LED_SMD:LED_0603", "F.Cu", Some("C99999"), "smd"),
            ("U3", "Package_SO:SOIC-8", "F.Cu", Some("C9864"), "smd"),
            ("R2", "Resistor_SMD:R_0402_1005Metric", "F.Cu", None, "smd dnp"),
            ("U1", "BGA:BGA624", "B.Cu", None, "smd"),
            ("TP1", "TestPoint:TP_1mm", "B.Cu", None, "smd"),
            ("J3", "Connector:Tag-Connect_TC2050", "F.Cu", None, "smd"),
            ("R3", "Resistor_SMD:R_0402_1005Metric", "F.Cu", Some("C17168"), "smd exclude_from_bom"),
        ];
        for (r, layer, l) in over {
            let e = base.iter_mut().find(|x| x.0 == *r).unwrap();
            e.2 = layer;
            e.3 = *l;
        }
        let mut s = "(kicad_pcb (version 20240108) (generator \"pcbnew\")\n".to_string();
        for (r, lib, layer, l, a) in base {
            s += &fp(r, lib, layer, l, a);
        }
        s + ")"
    }

    const CSV: &str = "lcsc,class,stock,mpn,package,description,refs,checked\n\
C25744,base,1000,R10K,0402,\"10k, 1%\",R1,2026-12-01\n\
C1525,base,37123808,CL05B104,0402,100nF,C1,2026-12-01\n\
C99999,expand,50,LED-X,0603,\"an \"\"LED\"\"\",D1,2026-12-01\n\
C9864,expand,2000,TPS5430DDAR,SOIC-8,buck,U3,2026-12-01\n";

    fn cfg() -> BomCheckCfg {
        BomCheckCfg {
            exclude: Some("U1|U2".into()),
            bare: Some(r"(TP|FID|MH)\d+".into()),
            bare_footprint: Some(".*Tag-Connect.*".into()),
            basic_only: Some(r"(R|C|D)\d+".into()),
            ..Default::default()
        }
    }

    fn eval(c: &BomCheckCfg, pcb: &str, table: Option<&str>) -> CheckResult {
        let sch = parse_netlist(NET, &c.field).unwrap();
        let pcb = parse_board(pcb, &c.field).unwrap();
        let t = table.map(|t| parse_table(t).unwrap());
        evaluate(c, Some(&sch), &pcb, t.as_ref()).unwrap()
    }

    fn refs(v: &Value) -> Vec<String> {
        v.as_array().unwrap().iter().map(|x| x["ref"].as_str().map(String::from).unwrap_or_else(|| x.as_str().unwrap_or("").into())).collect()
    }

    #[test]
    fn parses_netlist_board_and_table() {
        let n = parse_netlist(NET, "LCSC").unwrap();
        assert_eq!(n.len(), 9);
        let r1 = &n[0];
        assert_eq!((r1.reference.as_str(), r1.value.as_str(), r1.number.as_str(), r1.dnp), ("R1", "10k", "C25744", false));
        assert!(n.iter().find(|p| p.reference == "R2").unwrap().dnp);
        assert!(n.iter().find(|p| p.reference == "R3").unwrap().exclude_from_bom);
        assert_eq!(n.iter().find(|p| p.reference == "U1").unwrap().number, "");
        let b = parse_board(&pcb_text(&[]), "LCSC").unwrap();
        assert_eq!(b.len(), 9);
        let u1 = b.iter().find(|p| p.reference == "U1").unwrap();
        assert_eq!((u1.side, u1.footprint.as_str()), (Some('B'), "BGA:BGA624"));
        assert!(b.iter().find(|p| p.reference == "R2").unwrap().dnp);
        assert_eq!(b[0].number, "C25744");
        // older fp_text form
        let old = parse_board("(kicad_pcb (footprint \"X:Y\" (layer \"B.Cu\") (fp_text reference \"R9\" (at 0 0)) (fp_text value \"1k\" (at 0 0))))", "LCSC").unwrap();
        assert_eq!((old[0].reference.as_str(), old[0].value.as_str(), old[0].side), ("R9", "1k", Some('B')));
        let t = parse_table(CSV).unwrap();
        assert!(t.has_stock);
        assert_eq!(t.rows["C99999"], Row { class: "expand".into(), stock: Some(50), mpn: "LED-X".into(), checked: "2026-12-01".into() });
        assert_eq!(t.rows.len(), 4);
        assert!(parse_table("a,b\n1,2\n").is_err());
        assert!(parse_table("lcsc,class,stock\nC1,base,lots\n").is_err());
        assert_eq!(csv_rows("a,\"b,\"\"c\"\"\nd\"\r\ne,f"), vec![vec!["a".to_string(), "b,\"c\"\nd".into()], vec!["e".into(), "f".into()]]);
        assert!(ref_key("C10") > ref_key("C2"));
    }

    #[test]
    fn fitted_rules() {
        let r = eval(&cfg(), &pcb_text(&[]), None);
        // R1 C1 D1 U3 fitted; R2 dnp, R3 exclude_from_bom, U1 excluded, TP1 bare ref, J3 bare footprint
        assert_eq!(r.metrics["fitted"], 4, "{}", r.metrics);
        assert_eq!(r.metrics["not_fitted"], json!({"bare": 2, "dnp": 1, "exclude_from_bom": 1, "excluded": 1}));
        assert_eq!(r.status, Status::Pass, "{}", r.summary);
        // no table: class / stock are skipped, not failed
        assert_eq!(r.metrics["verdicts"]["basic_only"], "skip");
        assert_eq!(r.metrics["verdicts"]["stock"], "skip");
        assert!(r.summary.contains("no class table"), "{}", r.summary);
        assert_eq!(r.details["bottom_excluded"], json!(["U1"]));
    }

    #[test]
    fn lcsc_present_and_matches_board() {
        let mut c = cfg();
        // a malformed number on a fitted part, and a board field that differs
        let net = NET.replace("\"C9864\"", "\"c9864x\"");
        let sch = parse_netlist(&net, "LCSC").unwrap();
        let pcb = parse_board(&pcb_text(&[("C1", "F.Cu", Some("C1"))]), "LCSC").unwrap();
        let r = evaluate(&c, Some(&sch), &pcb, None).unwrap();
        assert_eq!(r.status, Status::Fail);
        assert_eq!(refs(&r.details["lcsc_missing"]), ["U3"]);
        assert_eq!(r.metrics["verdicts"]["lcsc_present"], "fail");
        assert_eq!(r.metrics["verdicts"]["lcsc_matches_board"], "fail");
        assert_eq!(
            r.details["mismatch"],
            json!([{"ref": "C1", "value": "100n", "schematic": "C1525", "board": "C1"}, {"ref": "U3", "value": "TPS5430", "schematic": "c9864x", "board": "C9864"}])
        );
        assert!(r.summary.contains("FAIL lcsc_present,lcsc_matches_board"), "{}", r.summary);
        // a custom number pattern accepts it
        c.number = Some(r"[cC]\d+x?".into());
        let r = evaluate(&c, Some(&sch), &pcb, None).unwrap();
        assert_eq!(r.details["lcsc_missing"], json!([]));
        // board missing the field entirely
        let r = eval(&cfg(), &pcb_text(&[("R1", "F.Cu", None)]), None);
        assert_eq!(r.details["mismatch"][0]["board"], "");
    }

    #[test]
    fn top_only() {
        let r = eval(&cfg(), &pcb_text(&[("C1", "B.Cu", Some("C1525"))]), None);
        assert_eq!(r.metrics["verdicts"]["top_only"], "fail");
        assert_eq!(refs(&r.details["bottom"]), ["C1"]);
        // excluded / bare parts on the bottom are fine (U1, TP1 already are)
        assert_eq!(eval(&cfg(), &pcb_text(&[]), None).metrics["bottom"], 0);
    }

    #[test]
    fn basic_only_and_stock() {
        let r = eval(&cfg(), &pcb_text(&[]), Some(CSV));
        // D1 is extended (fails), U3 is extended but not under basic_only (info)
        assert_eq!(r.status, Status::Fail);
        assert_eq!(r.metrics["verdicts"]["basic_only"], "fail");
        assert_eq!(refs(&r.details["not_basic"]), ["D1"]);
        assert_eq!(r.details["not_basic"][0]["class"], "expand");
        assert_eq!(refs(&r.details["extended_other"]), ["U3"]);
        assert_eq!(r.metrics["basic_checked"], 3);
        assert_eq!(r.metrics["classes"], json!({"base": 2, "expand": 2}));
        // stock reported, no minimum: pass
        assert_eq!(r.metrics["verdicts"]["stock"], "pass");
        assert_eq!(r.details["min_stock_seen"], json!({"ref": "D1", "stock": 50}));
        // a missing code fails as not in table
        let csv = CSV.lines().filter(|l| !l.starts_with("C1525")).collect::<Vec<_>>().join("\n");
        let r = eval(&cfg(), &pcb_text(&[]), Some(&csv));
        assert_eq!(refs(&r.details["not_in_table"]), ["C1"]);
        assert_eq!(r.details["unknown_codes"], json!(["C1525"]));
        // min_stock
        let mut c = cfg();
        c.min_stock = Some(1500);
        let r = eval(&c, &pcb_text(&[]), Some(CSV));
        assert_eq!(r.metrics["verdicts"]["stock"], "fail");
        assert_eq!(refs(&r.details["low_stock"]), ["D1", "R1"]);
        // without a stock column: skip
        let nostock = "lcsc,class\nC25744,base\nC1525,base\nC99999,base\nC9864,expand\n";
        let r = eval(&c, &pcb_text(&[]), Some(nostock));
        assert_eq!(r.metrics["verdicts"]["stock"], "skip");
        assert_eq!(r.status, Status::Pass, "{}", r.summary);
        // basic_class is configurable
        let mut c = cfg();
        c.basic_class = "expand".into();
        let r = eval(&c, &pcb_text(&[]), Some(CSV));
        assert_eq!(refs(&r.details["not_basic"]), ["C1", "R1"]);
        // no basic_only pattern: class is information only
        let mut c = cfg();
        c.basic_only = None;
        assert_eq!(eval(&c, &pcb_text(&[]), Some(CSV)).metrics["verdicts"]["basic_only"], "skip");
    }

    #[test]
    fn exceptions() {
        let mut c = cfg();
        c.exceptions = vec![BomException { reference: "D1".into(), lcsc: Some("C99999".into()), reason: "owner ok".into() }];
        let r = eval(&c, &pcb_text(&[]), Some(CSV));
        assert_eq!(r.status, Status::Pass, "{}", r.summary);
        assert_eq!(refs(&r.details["accepted"]), ["D1"]);
        assert_eq!(r.details["accepted"][0]["reason"], "owner ok");
        // the exception is pinned to its number: another code is not accepted
        c.exceptions[0].lcsc = Some("C11111".into());
        let r = eval(&c, &pcb_text(&[]), Some(CSV));
        assert_eq!(refs(&r.details["not_basic"]), ["D1"]);
        assert_eq!(r.details["unused_exceptions"], json!([{"ref": "D1", "lcsc": "C11111"}]));
        // no number: any code of the ref
        c.exceptions[0].lcsc = None;
        assert_eq!(eval(&c, &pcb_text(&[]), Some(CSV)).status, Status::Pass);
    }

    #[test]
    fn board_only_without_schematic() {
        let c = cfg();
        let pcb = parse_board(&pcb_text(&[("C1", "F.Cu", None)]), "LCSC").unwrap();
        let r = evaluate(&c, None, &pcb, None).unwrap();
        assert_eq!(r.metrics["source"], "board");
        assert_eq!(r.metrics["verdicts"]["lcsc_matches_board"], "skip");
        assert_eq!(refs(&r.details["lcsc_missing"]), ["C1"]);
        assert!(r.summary.contains("no schematic"), "{}", r.summary);
    }

    #[test]
    fn json_shape() {
        let r = eval(&cfg(), &pcb_text(&[]), Some(CSV));
        let j = serde_json::to_value(&r).unwrap();
        assert_eq!(j["name"], "bom");
        assert_eq!(j["status"], "fail");
        assert!(!r.summary.contains('\n'));
        for k in ["lcsc_present", "lcsc_matches_board", "top_only", "basic_only", "stock"] {
            assert!(j["metrics"]["verdicts"][k].is_string(), "{k}");
        }
    }
}
