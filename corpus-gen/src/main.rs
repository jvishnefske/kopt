//! corpus-gen <family> --seed S [key=value ...] [--variant plain|partial|congested] --out model.json
//! corpus-gen suite --out DIR
//! corpus-gen check model.json [--no-clearance] (built-in clearance + connectivity check, JSON report)
//! corpus-gen load model.json             (loader probe: kopt::model::Model accepts it; counts)
//! corpus-gen list                        (families and the standard suite)

use std::path::PathBuf;

use corpus_gen::families::{Params, FAMILIES};
use corpus_gen::suite;

fn usage() -> ! {
    eprintln!(
        "usage:\n  corpus-gen <family> --seed S [key=value ...] [--variant plain|partial|congested] --out model.json\n  corpus-gen suite --out DIR\n  corpus-gen check model.json\n  corpus-gen load model.json\n  corpus-gen list\nfamilies: {}",
        FAMILIES.join(", ")
    );
    std::process::exit(2)
}

fn main() -> anyhow::Result<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let Some(cmd) = args.first().cloned() else { usage() };
    let mut out: Option<PathBuf> = None;
    let mut seed = 1u64;
    let mut variant = "plain".to_string();
    let mut kv = vec![];
    let mut pos = vec![];
    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--out" => {
                out = args.get(i + 1).map(PathBuf::from);
                i += 1;
            }
            "--seed" => {
                seed = args.get(i + 1).and_then(|s| s.parse().ok()).unwrap_or_else(|| usage());
                i += 1;
            }
            "--variant" => {
                variant = args.get(i + 1).cloned().unwrap_or_else(|| usage());
                i += 1;
            }
            s if s.contains('=') => kv.push(s.trim_start_matches("--").to_string()),
            "--no-clearance" => {}
            s if s.starts_with("--") => {
                // --key value form
                let v = args.get(i + 1).cloned().unwrap_or_else(|| usage());
                kv.push(format!("{}={v}", &s[2..]));
                i += 1;
            }
            s => pos.push(s.to_string()),
        }
        i += 1;
    }
    match cmd.as_str() {
        "suite" => {
            let out = out.unwrap_or_else(|| usage());
            let w = suite::run_suite(&out)?;
            let known = w.iter().filter(|x| x.feasible == "known").count();
            eprintln!("{} boards ({known} with a certified reference) in {}", w.len(), out.display());
        }
        "check" => {
            let p = pos.first().unwrap_or_else(|| usage());
            let m = kopt::model::Model::load(std::path::Path::new(p))?;
            let o = corpus_gen::check::Opts { clearance: !args.iter().any(|a| a == "--no-clearance"), ..Default::default() };
            let r = corpus_gen::check::check_opts(&m, &o);
            println!("{}", serde_json::to_string_pretty(&r)?);
        }
        "load" => {
            // loader probe: does kopt::model::Model accept the file? (counts only, no checks)
            let p = pos.first().unwrap_or_else(|| usage());
            let t = std::time::Instant::now();
            let m = kopt::model::Model::load(std::path::Path::new(p))?;
            let pads: usize = m.footprints.iter().map(|f| f.pads.len()).sum();
            let arcs = m.tracks.iter().filter(|t| t.mid.is_some()).count();
            let fills: usize = m.zones.iter().map(|z| z.fills.values().map(|v| v.len()).sum::<usize>()).sum();
            println!("{}", serde_json::json!({"ok": true, "layers": m.layers.len(), "nets": m.nets.len(), "footprints": m.footprints.len(), "pads": pads,
                "tracks": m.tracks.len(), "arcs": arcs, "vias": m.vias.len(), "zones": m.zones.len(), "fill_polys": fills,
                "rule_areas": m.rule_areas.len(), "dru_rules": m.dru.len(), "seconds": t.elapsed().as_secs_f64()}));
        }
        "list" => {
            println!("families: {}", FAMILIES.join(", "));
            for e in suite::SUITE {
                println!("{}-{}  seeds {:?}  variants {:?}  {:?}", e.family, e.label, e.seeds, e.variants, e.params);
            }
        }
        fam if FAMILIES.contains(&fam) => {
            let out = out.unwrap_or_else(|| usage());
            let params = Params::parse(&kv)?;
            let mut g = suite::build(fam, &params, seed, &variant)?;
            let dir = out.parent().map(|p| p.to_path_buf()).unwrap_or_default();
            let dir = if dir.as_os_str().is_empty() { PathBuf::from(".") } else { dir };
            let stem = out.file_name().unwrap().to_string_lossy().trim_end_matches(".json").to_string();
            let group = format!("{fam}-{}", params.tag());
            let w = suite::write(&dir, &stem, fam, &group, &variant, &params, seed, &mut g)?;
            println!("{}", serde_json::to_string_pretty(&w.meta)?);
        }
        _ => usage(),
    }
    Ok(())
}
