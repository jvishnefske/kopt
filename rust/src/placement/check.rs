//! `kopt check BOARD loops` and `kopt check BOARD perimeter`: what the placement stages see, as reports.
//!
//! `loops` lists every detected critical loop with its members, length, area and cost (it informs: it passes
//! unless a declared loop names something the board does not have). `perimeter` fails on an open or missing
//! outline and reports the board area, cutouts, edge connectors and how much of the board the parts take.
use serde_json::{json, Value};

use super::loops::{self, LoopParams};
use super::perimeter::{self, EdgeParams, Perimeter};
use crate::check::{Check, CheckResult, Ctx};
use crate::config::Config;
use crate::model::Model;

pub struct Loops;

impl Check for Loops {
    fn name(&self) -> &'static str {
        "loops"
    }
    fn about(&self) -> &'static str {
        "critical loops ([loops]): connector protection, bypass capacitors, converter loops; members, length, area, cost"
    }
    fn run(&self, ctx: &Ctx) -> CheckResult {
        let r = crate::tune::extract(ctx.kicad, &ctx.board, &ctx.work.join("loops.model.json")).and_then(|m| loops_verdict(&m, ctx.cfg));
        r.unwrap_or_else(|e| CheckResult::error(self.name(), &e))
    }
}

/// The `loops` check result of a model (no KiCad needed).
pub fn loops_verdict(m: &Model, cfg: &Config) -> anyhow::Result<CheckResult> {
    let p = LoopParams::new(cfg)?;
    let d = loops::detect(m, &p)?;
    let rep = loops::report(&d, m, &p);
    let count = |k: &str| rep["loops"].as_array().map(|a| a.iter().filter(|l| l[k] == json!(false)).count()).unwrap_or(0);
    let (order, keep) = (count("order_ok"), count("keepaway_ok"));
    let per: Vec<String> = rep["classes"].as_object().map(|o| o.iter().map(|(k, v)| format!("{} {k}", v["loops"])).collect()).unwrap_or_default();
    let summary = format!(
        "{} loops ({}), total {} mm / {} mm2{}{}",
        d.loops.len(),
        if per.is_empty() { "none".to_string() } else { per.join(", ") },
        rep["total"]["length_mm"],
        rep["total"]["area_mm2"],
        if order > 0 { format!("; {order} protection part(s) behind what they protect") } else { String::new() },
        if keep > 0 { format!("; {keep} feedback part(s) inside the switch-node keep-away") } else { String::new() }
    );
    let metrics = json!({"loops": d.loops.len(), "classes": rep["classes"], "total": rep["total"], "order_violations": order, "keepaway_violations": keep, "skipped": d.skipped.len()});
    let text = loops::table(&rep, None);
    Ok(CheckResult::verdict("loops", true, summary, metrics).with_details(json!({"loops": rep["loops"], "skipped": rep["skipped"], "text": text})))
}

pub struct PerimeterCheck;

impl Check for PerimeterCheck {
    fn name(&self) -> &'static str {
        "perimeter"
    }
    fn about(&self) -> &'static str {
        "board perimeter ([perimeter]): Edge.Cuts chained into the outer boundary and cutouts (open outline = fail), edge connectors, board usage"
    }
    fn run(&self, ctx: &Ctx) -> CheckResult {
        let r = crate::tune::extract(ctx.kicad, &ctx.board, &ctx.work.join("perimeter.model.json")).and_then(|m| perimeter_verdict(&m, ctx.cfg));
        r.unwrap_or_else(|e| CheckResult::error(self.name(), &e))
    }
}

fn r3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0 + 0.0
}

/// The perimeter facts of a model as JSON (also the `perimeter` block of `kopt place`).
pub fn perimeter_json(m: &Model, per: &Perimeter, ep: &EdgeParams) -> Value {
    let u = perimeter::usage(m, per);
    let edge = perimeter::edge_parts(m, per, ep);
    let bb = per.bbox();
    json!({
        "source": per.source, "closed": per.closed(), "errors": per.errors(), "shapes": per.shapes, "bridged_gaps": per.bridged, "max_gap_mm": r3(per.max_gap), "skipped": per.skipped,
        "boards": per.polys.len(), "cutouts": per.cutouts(), "length_mm": r3(per.length()),
        "bbox": if per.polys.is_empty() { Value::Null } else { json!([r3(bb[0]), r3(bb[1]), r3(bb[2]), r3(bb[3])]) },
        "area_mm2": r3(u.board_area), "cutout_area_mm2": r3(u.cutout_area),
        "usage": {"parts_front_mm2": r3(u.parts_area_front), "parts_back_mm2": r3(u.parts_area_back), "fill_front": r3(u.fill_front), "fill_back": r3(u.fill_back),
                  "free_front_mm2": r3(u.free_front), "free_back_mm2": r3(u.free_back), "parts_bbox": u.parts_bbox.map(r3), "bbox_fill": r3(u.bbox_fill)},
        "edge_parts": edge,
    })
}

/// The `perimeter` check result of a model (no KiCad needed).
pub fn perimeter_verdict(m: &Model, cfg: &Config) -> anyhow::Result<CheckResult> {
    let ep = EdgeParams::new(cfg)?;
    let per = Perimeter::detect(m, ep.gap);
    let j = perimeter_json(m, &per, &ep);
    let edge = j["edge_parts"].as_array().cloned().unwrap_or_default();
    let wrong: Vec<&str> = edge.iter().filter(|e| e["faces_out"] == json!(false)).filter_map(|e| e["reference"].as_str()).collect();
    let summary = if per.closed() {
        format!(
            "closed ({}): {} mm2 in {} piece(s), {} cutout(s), {} mm of edge; parts take {:.1} % front / {:.1} % back; {} edge part(s){}{}",
            per.source,
            j["area_mm2"],
            per.polys.len(),
            per.cutouts(),
            j["length_mm"],
            100.0 * j["usage"]["fill_front"].as_f64().unwrap_or(0.0),
            100.0 * j["usage"]["fill_back"].as_f64().unwrap_or(0.0),
            edge.len(),
            if per.bridged > 0 { format!("; {} gap(s) bridged, largest {} mm", per.bridged, j["max_gap_mm"]) } else { String::new() },
            if wrong.is_empty() { String::new() } else { format!("; mating face not outward: {}", wrong.join(", ")) }
        )
    } else {
        per.errors().join("; ")
    };
    let mut text = String::new();
    for e in &edge {
        text += &format!(
            "edge {:<6} side {} gap {:>7.3} mm  {}{}{}\n",
            e["reference"].as_str().unwrap_or(""),
            e["side"].as_str().unwrap_or(""),
            e["gap"].as_f64().unwrap_or(0.0),
            e["source"].as_str().unwrap_or(""),
            if e["through_hole"] == json!(true) { ", through-hole" } else { "" },
            match e["faces_out"].as_bool() {
                Some(true) => ", mating face outward",
                Some(false) => ", MATING FACE NOT OUTWARD",
                None => "",
            }
        );
    }
    for s in per.skipped.iter() {
        text += &format!("skipped shape: {s}\n");
    }
    let metrics = json!({"closed": per.closed(), "source": per.source, "area_mm2": j["area_mm2"], "cutouts": j["cutouts"], "open_chains": per.open.len(), "bridged_gaps": per.bridged,
        "edge_parts": edge.len(), "fill_front": j["usage"]["fill_front"], "fill_back": j["usage"]["fill_back"], "free_front_mm2": j["usage"]["free_front_mm2"]});
    Ok(CheckResult::verdict("perimeter", per.closed(), summary, metrics).with_details(json!({"perimeter": j, "open": per.open, "text": text})))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::check::Status;
    use crate::model::EdgeShape;
    use crate::placement::loops::tests::{buck_board, protection_board};

    #[test]
    fn loops_check_reports_and_passes() {
        let r = loops_verdict(&buck_board(false), &Config::default()).unwrap();
        assert_eq!(r.status, Status::Pass);
        assert_eq!((r.metrics["loops"].as_u64(), r.metrics["keepaway_violations"].as_u64(), r.metrics["order_violations"].as_u64()), (Some(10), Some(1), Some(0)));
        assert!(r.summary.contains("8 converter") && r.summary.contains("2 bypass") && r.summary.contains("keep-away"), "{}", r.summary);
        assert!(r.details["text"].as_str().unwrap().contains("hot-loop"));
        assert_eq!(r.details["loops"].as_array().unwrap().len(), 10);
        let r = loops_verdict(&protection_board(), &Config::default()).unwrap();
        assert!(r.summary.starts_with("8 loops (8 connector)"), "{}", r.summary);
        // a declared loop with a typo is an error, not a silent pass
        let c = Config::parse("[[loops.loop]]\nnodes = ['NOPE.1', 'U1.1']\n").unwrap();
        assert!(loops_verdict(&buck_board(false), &c).is_err());
        // an empty board has no loops and still passes
        let r = loops_verdict(&crate::zoo::fixtures::empty_netlist(), &Config::default()).unwrap();
        assert!(r.status == Status::Pass && r.summary.starts_with("0 loops (none)"));
    }

    #[test]
    fn perimeter_check_passes_closed_and_fails_open() {
        let mut m = buck_board(false);
        let r = perimeter_verdict(&m, &Config::default()).unwrap();
        assert_eq!(r.status, Status::Pass);
        assert!(r.summary.starts_with("closed (kicad-outline): 4800.0 mm2 in 1 piece(s), 0 cutout(s)"), "{}", r.summary);
        assert_eq!(r.metrics["edge_parts"], json!(0));
        // an open outline fails and names the loose ends
        let line = |a: (f64, f64), b: (f64, f64)| EdgeShape { kind: "line".into(), pts: vec![a, b], ..Default::default() };
        m.edge_shapes = vec![line((0.0, 0.0), (80.0, 0.0)), line((80.0, 0.0), (80.0, 60.0)), line((80.0, 60.0), (0.0, 60.0)), line((0.0, 60.0), (0.0, 1.0))];
        let r = perimeter_verdict(&m, &Config::default()).unwrap();
        assert_eq!(r.status, Status::Fail);
        assert!(r.summary.contains("open outline") && r.summary.contains("(0.0000, 1.0000)"), "{}", r.summary);
        assert_eq!(r.metrics["open_chains"], json!(1));
        // closed by a larger tolerance, with a connector on the edge facing the wrong way
        let mut c = Config::parse("[perimeter]\ngap = 1.5\n[edge_footprints]\n'USBX' = { mate = [0, 1] }\n").unwrap();
        c.validate().unwrap();
        let j: crate::model::Footprint = serde_json::from_value(json!({"ref": "J9", "lib_id": "Lib:USBX", "x": 40.0, "y": 2.0, "side": "F", "bbox": [35.0, 0.0, 45.0, 4.0], "pads": []})).unwrap();
        m.footprints.push(j);
        let r = perimeter_verdict(&m, &c).unwrap();
        assert_eq!(r.status, Status::Pass);
        assert!(r.summary.contains("1 gap(s) bridged") && r.summary.contains("mating face not outward: J9"), "{}", r.summary);
        assert!(r.details["text"].as_str().unwrap().contains("MATING FACE NOT OUTWARD"));
        assert_eq!(r.details["perimeter"]["edge_parts"][0]["side"], json!("N"));
        // both are registered, and neither is part of `all`
        for n in ["loops", "perimeter"] {
            let c = crate::check::get(n).unwrap();
            assert!(!c.in_all() && !c.about().is_empty());
        }
    }
}
