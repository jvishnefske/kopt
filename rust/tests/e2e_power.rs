//! End-to-end tests of `kopt power` against real KiCad (ignored by default: they need kicad-cli, KiCad's Python and a
//! board).
//!
//!   cargo test --release --test e2e_power -- --ignored --test-threads 1
//!
//! Boards: the coldfire corpus board (as `e2e_kicad.rs`: `$KOPT_E2E_BOARD`, `$KOPT_CORPUS`, ...) with a 1 A `+3.3V`
//! rail; and, when `$KOPT_E2E_STRIPS_BOARD` and `$KOPT_E2E_STRIPS_CONFIG` name a board (with its .kicad_pro /
//! .kicad_dru next to it) and a kopt config, a `power strips` replay on it (expects 83 track_width errors before, 0
//! after, and no new DRC error; the numbers belong to the maintainers' private board).
use std::path::{Path, PathBuf};
use std::process::Command;

fn coldfire() -> Option<PathBuf> {
    if let Ok(b) = std::env::var("KOPT_E2E_BOARD") {
        return Some(PathBuf::from(b));
    }
    let repo = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("..");
    let roots = [std::env::var("KOPT_CORPUS").ok().map(PathBuf::from), Some(repo.join("corpus/cache"))];
    roots.into_iter().flatten().map(|r| r.join("train/real/kicad-coldfire/half/kicad-coldfire.kicad_pcb")).find(|p| p.exists())
}

fn copy(b: &Path, tag: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("kopt-e2e-power-{tag}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    for ext in ["kicad_pcb", "kicad_pro", "kicad_dru"] {
        let s = b.with_extension(ext);
        if s.exists() {
            std::fs::copy(&s, d.join(s.file_name().unwrap())).unwrap();
        }
    }
    d.join(b.file_name().unwrap())
}

fn kopt(args: &[&str]) -> (i32, serde_json::Value) {
    let o = Command::new(env!("CARGO_BIN_EXE_kopt")).args(args).output().unwrap();
    let s = String::from_utf8_lossy(&o.stdout);
    let v = serde_json::from_str(&s).unwrap_or_else(|_| panic!("not JSON (exit {:?}): {s}\n{}", o.status.code(), String::from_utf8_lossy(&o.stderr)));
    (o.status.code().unwrap_or(-1), v)
}

#[test]
#[ignore]
fn rules_then_widen_on_coldfire() {
    let Some(b) = coldfire() else { return eprintln!("no E2E board") };
    let c = copy(&b, "widen");
    let d = c.parent().unwrap();
    let cfg = d.join("power.toml");
    std::fs::write(&cfg, "[stackup]\npreset = 'jlc-6l'\n[power.rails.P3V3]\nnet = '+3.3V'\ncurrent = 1.0\nsource = ['U1']\n").unwrap();
    let (cs, ps) = (cfg.to_str().unwrap(), c.to_str().unwrap());
    // rules: in place twice, the second run changes nothing
    let (code, v) = kopt(&["--config", cs, "--json", "-q", "power", "rules", ps, "--in-place"]);
    assert_eq!(code, 0, "{v}");
    assert_eq!(v["groups"][0]["outer"], 0.31);
    let dru = std::fs::read_to_string(c.with_extension("kicad_dru")).unwrap();
    assert!(dru.contains("kopt_pwr_1A0_outer") && dru.contains("(min 0.31mm)"));
    let (_, v) = kopt(&["--config", cs, "--json", "-q", "power", "rules", ps, "--in-place"]);
    assert_eq!(v["changed"], false);
    // widen: gated, written only on pass; the input is never touched
    let before = std::fs::read(&c).unwrap();
    let out = d.join("out/w.kicad_pcb");
    let (code, v) = kopt(&["--config", cs, "--json", "-q", "power", "widen", ps, "--split", "--out", out.to_str().unwrap()]);
    assert!(code == 0 || code == 1, "{v}");
    assert_eq!(std::fs::read(&c).unwrap(), before, "input untouched");
    assert!(v["op"]["nets"].is_object() && v["track_width"]["after"].is_u64(), "{v}");
    let tw = &v["track_width"];
    assert!(tw["length_after"].as_f64().unwrap() <= tw["length_before"].as_f64().unwrap() + 1e-6, "{tw}");
    if code == 0 {
        assert!(out.exists() && out.with_extension("kicad_dru").exists());
        assert_eq!(v["drc"]["new"], 0);
    } else {
        assert!(!out.exists());
    }
    std::fs::remove_dir_all(d).ok();
}

#[test]
#[ignore]
fn strips_replay() {
    let Ok(b) = std::env::var("KOPT_E2E_STRIPS_BOARD") else { return eprintln!("KOPT_E2E_STRIPS_BOARD not set") };
    let Ok(cfg) = std::env::var("KOPT_E2E_STRIPS_CONFIG").map(PathBuf::from) else { return eprintln!("KOPT_E2E_STRIPS_CONFIG not set") };
    let c = copy(Path::new(&b), "board");
    let out = c.parent().unwrap().join("s/board.kicad_pcb");
    let (code, v) = kopt(&["--config", cfg.to_str().unwrap(), "--json", "-q", "power", "strips", c.to_str().unwrap(), "--out", out.to_str().unwrap(), "--carve", "^PWR_PLANE_L4$"]);
    assert_eq!(code, 0, "{v}");
    assert_eq!(v["track_width"]["before"], 83);
    assert_eq!(v["track_width"]["after"], 0);
    assert_eq!(v["drc"]["new"], 0);
    std::fs::remove_dir_all(c.parent().unwrap()).ok();
}
