//! End-to-end tests of the `kopt` binary against real KiCad (ignored by default: they need kicad-cli and KiCad's
//! Python, found as `kopt` finds them, and a corpus board).
//!
//!   cargo test --release --test e2e_kicad -- --ignored
//!
//! Board: `$KOPT_E2E_BOARD` (a .kicad_pcb with its .kicad_pro), else `$KOPT_CORPUS` (default
//! `<repo>/corpus/cache`) `train/real/kicad-coldfire/half/kicad-coldfire.kicad_pcb`.
use std::path::{Path, PathBuf};
use std::process::Command;

fn board() -> Option<PathBuf> {
    if let Ok(b) = std::env::var("KOPT_E2E_BOARD") {
        return Some(PathBuf::from(b));
    }
    let repo = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("..");
    let roots = [std::env::var("KOPT_CORPUS").ok().map(PathBuf::from), Some(repo.join("corpus/cache"))];
    roots.into_iter().flatten().map(|r| r.join("train/real/kicad-coldfire/half/kicad-coldfire.kicad_pcb")).find(|p| p.exists())
}

/// A fresh copy of the board (+ project file) in a temp dir.
fn copy(b: &Path, tag: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("kopt-e2e-{tag}-{}", std::process::id()));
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
fn check_drc_unrouted() {
    let Some(b) = board() else { return eprintln!("no E2E board") };
    let c = copy(&b, "check");
    let (code, v) = kopt(&["check", c.to_str().unwrap(), "drc", "unrouted", "--json", "-q"]);
    assert!(code == 0 || code == 1, "{v}");
    let names: Vec<&str> = v["checks"].as_array().unwrap().iter().map(|c| c["name"].as_str().unwrap()).collect();
    assert_eq!(names, ["drc", "unrouted"]);
    for c in v["checks"].as_array().unwrap() {
        assert_ne!(c["status"], "error", "{c}");
    }
    // pcbnew connectivity and the DRC's unconnected items agree
    let u = v["checks"][1]["metrics"]["unrouted"].as_u64().unwrap();
    assert_eq!(v["checks"][0]["metrics"]["unconnected"].as_u64().unwrap(), u);
    // a stub check: registered, exit 2
    let (code, v) = kopt(&["check", c.to_str().unwrap(), "length", "--json", "-q"]);
    assert_eq!(code, 2);
    assert_eq!(v["checks"][0]["status"], "not_implemented");
}

#[test]
#[ignore]
fn route_out_gate_and_input_untouched() {
    let Some(b) = board() else { return eprintln!("no E2E board") };
    let c = copy(&b, "route");
    let before = std::fs::read(&c).unwrap();
    let out = c.with_file_name("routed.kicad_pcb");
    let (code, v) = kopt(&["route", c.to_str().unwrap(), "--preset", "fast", "--out", out.to_str().unwrap(), "--json", "-q"]);
    assert_eq!(code, 0, "{v}");
    assert_eq!(v["status"], "ok");
    assert_eq!(v["writeback"]["check"], 0);
    assert_eq!(v["drc"]["new"], 0, "{v}");
    assert!(v["unrouted"]["after"].as_u64() <= v["unrouted"]["before"].as_u64(), "{v}");
    assert_eq!(std::fs::read(&c).unwrap(), before, "the input must not change with --out");
    assert!(out.exists() && out.with_extension("kicad_pro").exists());
    // a KiCad lock on the target refuses the write
    let lock = out.with_file_name(format!("~{}.lck", out.file_name().unwrap().to_string_lossy()));
    std::fs::write(&lock, "").unwrap();
    let (code, v) = kopt(&["route", c.to_str().unwrap(), "--preset", "fast", "--out", out.to_str().unwrap(), "--json", "-q"]);
    assert_eq!(code, 2, "{v}");
    assert!(v["error"].as_str().unwrap().contains("open in KiCad"));
}

#[test]
#[ignore]
fn route_no_apply_emits_edits() {
    let Some(b) = board() else { return eprintln!("no E2E board") };
    let c = copy(&b, "noapply");
    let e = c.with_file_name("edits.json");
    let (code, v) = kopt(&["route", c.to_str().unwrap(), "--preset", "classic", "--no-apply", "--emit-edits", e.to_str().unwrap(), "--json", "-q"]);
    assert_eq!(code, 0, "{v}");
    let ed: serde_json::Value = serde_json::from_slice(&std::fs::read(&e).unwrap()).unwrap();
    assert!(ed["routes"].is_object() && ed["rip_teardrops"].is_array());
    // every rip names a KiCad uuid of the board (the write-back base is the extracted model, not the canonical one)
    let text = std::fs::read_to_string(&c).unwrap();
    for u in ed["rip_uuids"].as_array().unwrap() {
        assert!(text.contains(u.as_str().unwrap()), "rip of a uuid the board does not have: {u}");
    }
}
