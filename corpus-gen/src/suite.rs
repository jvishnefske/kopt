//! The standard synthetic set and the writer shared with the single-board CLI.
//!
//! Every board is written as `<name>.json` (start state), `<name>.ref.json` (certified reference routing, only
//! when feasible = known) and `<name>.meta.json` (family, group, parameters, seed, feasibility, statistics,
//! checksums). `group` is the split unit: all seeds and variants of one parameter set share a group, so
//! near-duplicates never straddle the train / validation / held-out split (corpus/splits.toml).

use std::path::Path;

use serde_json::{json, Value};

use crate::board::{model_json, Board};
use crate::families::{self, finish, variants, Gen, Params};
use crate::util::sha256_hex;

pub struct Entry {
    pub family: &'static str,
    pub label: &'static str,
    pub params: &'static [(&'static str, &'static str)],
    pub seeds: &'static [u64],
    /// derived start states written in addition to the plain one: "partial", "congested"
    pub variants: &'static [&'static str],
}

// one seed where the generator draws nothing at these parameters (identical boards otherwise; the suite test
// rejects duplicates)
pub const SUITE: &[Entry] = &[
    // BGA escape
    Entry { family: "bga", label: "p1.0-n8-l4", params: &[("pitch", "1.0"), ("n", "8"), ("layers", "4"), ("planes", "1")], seeds: &[1], variants: &[] },
    Entry { family: "bga", label: "p0.8-n12-l6-far", params: &[("pitch", "0.8"), ("n", "12"), ("layers", "6"), ("planes", "1"), ("caps", "far")], seeds: &[1], variants: &["partial"] },
    Entry { family: "bga", label: "p0.8-n16-l6-same-rnd", params: &[("pitch", "0.8"), ("n", "16"), ("layers", "6"), ("planes", "1"), ("caps", "same"), ("depop", "random"), ("depop_frac", "0.08")], seeds: &[1], variants: &[] },
    Entry { family: "bga", label: "p0.8-n10-l4-noplane", params: &[("pitch", "0.8"), ("n", "10"), ("layers", "4"), ("planes", "0"), ("depop", "center")], seeds: &[1], variants: &[] },
    Entry { family: "bga", label: "p1.0-n20-l8-far", params: &[("pitch", "1.0"), ("n", "20"), ("layers", "8"), ("planes", "1"), ("caps", "far")], seeds: &[1], variants: &[] },
    Entry { family: "bga", label: "p0.65-n14-l8", params: &[("pitch", "0.65"), ("n", "14"), ("layers", "8"), ("planes", "1")], seeds: &[1], variants: &[] },
    Entry { family: "bga", label: "p0.5-n12-l6", params: &[("pitch", "0.5"), ("n", "12"), ("layers", "6"), ("planes", "1")], seeds: &[1], variants: &[] },
    Entry { family: "bga", label: "p0.4-n10-l4", params: &[("pitch", "0.4"), ("n", "10"), ("layers", "4"), ("planes", "1")], seeds: &[1], variants: &[] },
    // QFN / QFP / SOIC rings
    Entry { family: "ring", label: "qfn32-p0.5-l2", params: &[("pkg", "qfn"), ("per_side", "8"), ("pitch", "0.5"), ("layers", "2")], seeds: &[1, 2], variants: &["partial"] },
    Entry { family: "ring", label: "qfn40-p0.4-l4-fpc", params: &[("pkg", "qfn"), ("per_side", "10"), ("pitch", "0.4"), ("layers", "4"), ("conn", "fpc")], seeds: &[1], variants: &[] },
    Entry { family: "ring", label: "qfp64-p0.5-l2", params: &[("pkg", "qfp"), ("per_side", "16"), ("pitch", "0.5"), ("layers", "2")], seeds: &[1], variants: &[] },
    Entry { family: "ring", label: "qfp80-p0.65-l4-direct", params: &[("pkg", "qfp"), ("per_side", "20"), ("pitch", "0.65"), ("layers", "4"), ("passives", "0"), ("conn", "fpc")], seeds: &[1], variants: &[] },
    Entry { family: "ring", label: "soic16-l2", params: &[("pkg", "soic"), ("pins", "16"), ("pitch", "1.27"), ("layers", "2")], seeds: &[1, 2], variants: &[] },
    // buses and differential pairs
    Entry { family: "bus", label: "n8-bend-l2", params: &[("n", "8"), ("pairs", "2"), ("layers", "2"), ("bend", "1")], seeds: &[1, 2], variants: &["partial"] },
    Entry { family: "bus", label: "n16-bend-l4", params: &[("n", "16"), ("pairs", "4"), ("layers", "4"), ("bend", "1"), ("holes", "4"), ("keepouts", "3")], seeds: &[1], variants: &[] },
    Entry { family: "bus", label: "n12-straight-l2", params: &[("n", "12"), ("pairs", "3"), ("layers", "2"), ("bend", "0"), ("pitch_a", "0.5"), ("pitch_b", "0.8")], seeds: &[1, 2], variants: &[] },
    Entry { family: "bus", label: "n24-bend-l4", params: &[("n", "24"), ("pairs", "6"), ("layers", "4"), ("bend", "1"), ("bus2", "10")], seeds: &[1], variants: &[] },
    // random netlists (Rent locality)
    Entry { family: "rent", label: "p15-r0.5-l2", params: &[("parts", "15"), ("rent", "0.5"), ("layers", "2")], seeds: &[1, 2], variants: &[] },
    Entry { family: "rent", label: "p40-r0.6-l4", params: &[("parts", "40"), ("rent", "0.6"), ("layers", "4")], seeds: &[1], variants: &[] },
    Entry { family: "rent", label: "p80-r0.7-l6", params: &[("parts", "80"), ("rent", "0.7"), ("layers", "6"), ("density", "0.3")], seeds: &[1], variants: &[] },
    Entry { family: "rent", label: "p30-r0.75-l2-tht", params: &[("parts", "30"), ("rent", "0.75"), ("layers", "2"), ("tht", "0.3")], seeds: &[1], variants: &[] },
    // route-first lattice boards
    Entry { family: "lattice", label: "w15-n15-l2", params: &[("w", "15"), ("h", "10"), ("layers", "2"), ("nets", "15")], seeds: &[1, 2], variants: &[] },
    Entry { family: "lattice", label: "w30-n60-l2", params: &[("w", "30"), ("h", "20"), ("layers", "2"), ("nets", "60")], seeds: &[1], variants: &["partial", "congested"] },
    Entry { family: "lattice", label: "w40-n150-l4", params: &[("w", "40"), ("h", "30"), ("layers", "4"), ("nets", "150"), ("dmax", "40")], seeds: &[1], variants: &["congested"] },
    Entry { family: "lattice", label: "w60-n400-l6", params: &[("w", "60"), ("h", "45"), ("layers", "6"), ("nets", "400"), ("dmax", "60")], seeds: &[1], variants: &[] },
    // connector fields and DDR-like fly-by
    Entry { family: "conn", label: "hdr10x2-l2", params: &[("mode", "field"), ("kind", "header"), ("pins", "10"), ("pairs", "2"), ("layers", "2")], seeds: &[1], variants: &["partial"] },
    Entry { family: "conn", label: "fpc30-l2", params: &[("mode", "field"), ("kind", "fpc"), ("pins", "30"), ("pairs", "2"), ("layers", "2")], seeds: &[1], variants: &[] },
    Entry { family: "conn", label: "hdr12x3-l4-scr", params: &[("mode", "field"), ("kind", "header"), ("pins", "12"), ("pairs", "3"), ("layers", "4"), ("scramble", "0.3")], seeds: &[1], variants: &[] },
    Entry { family: "conn", label: "flyby2-l6", params: &[("mode", "flyby"), ("mems", "2"), ("layers", "6")], seeds: &[1], variants: &[] },
    Entry { family: "conn", label: "flyby4-l8", params: &[("mode", "flyby"), ("mems", "4"), ("layers", "8"), ("addr", "16")], seeds: &[1], variants: &[] },
    // power sections
    Entry { family: "power", label: "ics4-l4", params: &[("ics", "4"), ("layers", "4")], seeds: &[1, 2], variants: &["partial"] },
    Entry { family: "power", label: "ics9-l4-split", params: &[("ics", "9"), ("layers", "4"), ("split", "1")], seeds: &[1], variants: &[] },
    Entry { family: "power", label: "ics16-l6-sig", params: &[("ics", "16"), ("layers", "6"), ("signals", "12")], seeds: &[1], variants: &[] },
];

pub struct Written {
    pub name: String,
    pub group: String,
    pub feasible: String,
    pub meta: Value,
}

fn metrics(b: &Board) -> (usize, usize, f64) {
    let len: f64 = b.tracks.iter().map(|t| crate::geom::dist(t.a, t.b)).sum();
    (b.tracks.len(), b.vias.len(), (len * 1000.0).round() / 1000.0)
}

fn write_json(path: &Path, v: &Value) -> anyhow::Result<String> {
    let mut s = serde_json::to_string(v)?;
    s.push('\n');
    std::fs::write(path, &s)?;
    Ok(sha256_hex(s.as_bytes()))
}

/// write one generated board (start, optional reference, meta) as `<dir>/<name>.*`
pub fn write(dir: &Path, name: &str, family: &str, group: &str, variant: &str, params: &Params, seed: u64, g: &mut Gen) -> anyhow::Result<Written> {
    std::fs::create_dir_all(dir)?;
    g.start.name = name.into();
    let sm = g.start.model();
    let sj = model_json(&sm, &g.start);
    let s_hash = write_json(&dir.join(format!("{name}.json")), &sj)?;
    let mut files = json!({"start": format!("{name}.json")});
    let mut hashes = json!({"start": s_hash});
    let mut ref_stats = Value::Null;
    if let Some(r) = g.reference.as_mut() {
        r.name = name.into();
        let rm = r.model();
        let rj = model_json(&rm, r);
        let h = write_json(&dir.join(format!("{name}.ref.json")), &rj)?;
        files["reference"] = json!(format!("{name}.ref.json"));
        hashes["reference"] = json!(h);
        let (nt, nv, len) = metrics(r);
        ref_stats = json!({"tracks": nt, "vias": nv, "length_mm": len, "checker": g.check_ref.as_ref().map(|c| json!({"violations": c.n_violations, "unrouted": c.unrouted_total}))});
    }
    let pads: usize = sm.footprints.iter().map(|f| f.pads.len()).sum();
    let (nt, nv, len) = metrics(&g.start);
    let feasible = if g.reference.is_some() { "known" } else { "unknown" };
    let meta = json!({
        "name": name, "family": family, "group": group, "variant": variant, "params": params.0, "seed": seed,
        "feasible": feasible, "optimal_unrouted": if feasible == "known" { json!(0) } else { Value::Null },
        "generator": format!("corpus-gen {}", env!("CARGO_PKG_VERSION")),
        "fills": "approximate (corpus-gen); scripts/model_to_board.py --extract gives KiCad's",
        "stats": {
            "layers": sm.layers.len(), "nets": sm.nets.len(), "footprints": sm.footprints.len(), "pads": pads,
            "zones": sm.zones.len(), "rule_areas": sm.rule_areas.len(),
            "connections": g.check_start.connections, "start_unrouted": g.check_start.unrouted_total,
            "start_violations": g.check_start.n_violations, "start_tracks": nt, "start_vias": nv, "start_length_mm": len,
            "outline": sm.outline_bbox,
        },
        "reference": ref_stats,
        "notes": g.start.meta.notes,
        "files": files, "sha256": hashes,
    });
    write_json(&dir.join(format!("{name}.meta.json")), &meta)?;
    Ok(Written { name: name.into(), group: group.into(), feasible: feasible.into(), meta })
}

pub fn build(family: &str, params: &Params, seed: u64, variant: &str) -> anyhow::Result<Gen> {
    Ok(match variant {
        "congested" => {
            anyhow::ensure!(family == "lattice", "the congested variant exists for the lattice family only");
            variants::congested(params, seed)
        }
        "partial" => {
            let base = finish(families::generate(family, params, seed)?, true);
            variants::partial(&base, 0.5, 0.3, seed).ok_or_else(|| anyhow::anyhow!("partial: the base board has no certified reference"))?
        }
        "" | "plain" => finish(families::generate(family, params, seed)?, true),
        v => anyhow::bail!("unknown variant {v} (plain, partial, congested)"),
    })
}

pub fn run_suite(out: &Path) -> anyhow::Result<Vec<Written>> {
    let mut all = vec![];
    for e in SUITE {
        let params = Params::from(e.params);
        let group = format!("{}-{}", e.family, e.label);
        let dir = out.join(&group);
        for &seed in e.seeds {
            let mut vs = vec!["plain"];
            if seed == e.seeds[0] {
                vs.extend(e.variants.iter().copied());
            }
            for v in vs {
                let name = if v == "plain" { format!("{group}-s{seed}") } else { format!("{group}-s{seed}-{v}") };
                match build(e.family, &params, seed, v) {
                    Ok(mut g) => {
                        let w = write(&dir, &name, e.family, &group, v, &params, seed, &mut g)?;
                        eprintln!("{:<48} {:>8} nets {:>5} pads {:>6} conns {:>6}", w.name, w.feasible, w.meta["stats"]["nets"], w.meta["stats"]["pads"], w.meta["stats"]["connections"]);
                        all.push(w);
                    }
                    Err(err) => eprintln!("{name}: skipped: {err}"),
                }
            }
        }
    }
    let index: Vec<Value> = all
        .iter()
        .map(|w| json!({"name": w.name, "group": w.group, "family": w.meta["family"], "variant": w.meta["variant"], "feasible": w.feasible, "dir": w.group, "stats": w.meta["stats"], "reference": w.meta["reference"]}))
        .collect();
    write_json(&out.join("suite.json"), &json!({"generator": format!("corpus-gen {}", env!("CARGO_PKG_VERSION")), "boards": index}))?;
    Ok(all)
}
