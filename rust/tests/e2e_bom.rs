//! End-to-end `kopt check bom` against a real board with its schematic (ignored by default: needs kicad-cli and a
//! board directory).
//!
//!   KOPT_E2E_BOM_DIR=<dir with board.kicad_pcb + board.kicad_sch + sheets> cargo test --release --test e2e_bom -- --ignored
//!
//! The directory is copied to a temp dir first (the check only reads, but KiCad may write next to the files).
//! Config: `$KOPT_E2E_BOM_CONFIG`, else `examples/power.kopt.toml`.
use std::path::{Path, PathBuf};
use std::process::Command;

fn copy_dir(src: &Path, dst: &Path) {
    std::fs::create_dir_all(dst).unwrap();
    for e in std::fs::read_dir(src).unwrap().flatten() {
        let p = e.path();
        let name = p.file_name().unwrap().to_string_lossy().to_string();
        let keep = name.ends_with(".kicad_pcb") || name.ends_with(".kicad_pro") || name.ends_with(".kicad_dru") || name.ends_with(".kicad_sch") || name.ends_with(".kicad_sym") || name.ends_with("-lib-table");
        if p.is_file() && keep {
            std::fs::copy(&p, dst.join(&name)).unwrap();
        } else if p.is_dir() && name.ends_with(".pretty") {
            copy_dir(&p, &dst.join(&name));
        }
    }
}

#[test]
#[ignore]
fn check_bom_real_board() {
    let Ok(dir) = std::env::var("KOPT_E2E_BOM_DIR") else { return eprintln!("KOPT_E2E_BOM_DIR not set") };
    let repo = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("..");
    let cfg = std::env::var("KOPT_E2E_BOM_CONFIG").map(PathBuf::from).unwrap_or_else(|_| repo.join("examples/power.kopt.toml"));
    let d = std::env::temp_dir().join(format!("kopt-e2e-bom-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    copy_dir(Path::new(&dir), &d);
    let board = std::fs::read_dir(&d).unwrap().flatten().map(|e| e.path()).find(|p| p.extension().is_some_and(|x| x == "kicad_pcb")).expect("a .kicad_pcb");
    let o = Command::new(env!("CARGO_BIN_EXE_kopt")).args(["--config", cfg.to_str().unwrap(), "check", board.to_str().unwrap(), "bom", "--json", "-q"]).output().unwrap();
    let s = String::from_utf8_lossy(&o.stdout);
    let v: serde_json::Value = serde_json::from_str(&s).unwrap_or_else(|_| panic!("not JSON: {s}\n{}", String::from_utf8_lossy(&o.stderr)));
    let c = &v["checks"][0];
    assert_eq!(c["name"], "bom");
    assert!(c["status"] == "pass" || c["status"] == "fail", "{c}");
    assert_eq!(c["metrics"]["source"], if board.with_extension("kicad_sch").exists() { "schematic+board" } else { "board" });
    assert!(c["metrics"]["fitted"].as_u64().unwrap() > 0, "{c}");
    for k in ["lcsc_present", "lcsc_matches_board", "top_only", "basic_only", "stock"] {
        assert!(c["metrics"]["verdicts"][k].is_string(), "{k}: {c}");
    }
    assert_eq!(o.status.code(), Some(if c["status"] == "pass" { 0 } else { 1 }));
    let _ = std::fs::remove_dir_all(&d);
}
