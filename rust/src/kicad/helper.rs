//! The `kopt-kicad.py` helper: pcbnew operations run with KiCad's own Python (see `rust/kicad-helper/kopt_kicad.py`
//! for the ops and the stdout contract). The helper and the `kopt` package modules it wraps are embedded in the
//! binary and written to `$XDG_CACHE_HOME/kopt/helper-<hash>/` (else `~/.cache/kopt/...`; without either, a fresh
//! private temp dir). The directories must belong to this user (mode 0700), and every file is verified against the
//! embedded contents before each run (rewritten on mismatch), so nothing another user put there is ever executed.
use serde_json::Value;
use sha2::{Digest, Sha256};
use std::path::{Path, PathBuf};
use std::process::Command;

use super::locate::KicadPython;

/// Embedded files: (relative path in the helper dir, contents).
pub const FILES: [(&str, &str); 14] = [
    ("kopt_kicad.py", include_str!("../../kicad-helper/kopt_kicad.py")),
    ("kopt_power.py", include_str!("../../kicad-helper/kopt_power.py")),
    ("kopt_power_edit.py", include_str!("../../kicad-helper/kopt_power_edit.py")),
    ("kopt/__init__.py", include_str!("../../../kopt/__init__.py")),
    ("kopt/model.py", include_str!("../../../kopt/model.py")),
    ("kopt/sexpr.py", include_str!("../../../kopt/sexpr.py")),
    ("kopt/geom.py", include_str!("../../../kopt/geom.py")),
    ("kopt/rules.py", include_str!("../../../kopt/rules.py")),
    ("kopt/config.py", include_str!("../../../kopt/config.py")),
    ("kopt/writer.py", include_str!("../../../kopt/writer.py")),
    ("kopt/project.py", include_str!("../../../kopt/project.py")),
    ("kopt/connectivity.py", include_str!("../../../kopt/connectivity.py")),
    ("kopt/rs_bridge.py", include_str!("../../../kopt/rs_bridge.py")),
    ("kopt/safe_paths.py", include_str!("../../../kopt/safe_paths.py")),
];

/// The helper protocol version this binary speaks (`HELPER_VERSION` in kopt_kicad.py).
pub const HELPER_VERSION: i64 = 2;

/// Content hash of the embedded files (names the cache directory).
pub fn files_hash() -> String {
    let mut h = Sha256::new();
    for (p, c) in FILES {
        h.update(p.as_bytes());
        h.update([0]);
        h.update(c.as_bytes());
        h.update([0]);
    }
    h.finalize().iter().take(8).map(|b| format!("{b:02x}")).collect()
}

/// Our own cache root: `$XDG_CACHE_HOME/kopt`, else `~/.cache/kopt`; None without either (then a fresh private
/// temp dir is used). Never a shared, predictable path: another local user could plant code there.
fn cache_root() -> Option<PathBuf> {
    if let Some(d) = std::env::var_os("XDG_CACHE_HOME").filter(|s| !s.is_empty()).map(PathBuf::from).filter(|d| d.is_absolute()) {
        return Some(d.join("kopt"));
    }
    std::env::var_os("HOME").filter(|s| !s.is_empty()).map(PathBuf::from).filter(|h| h.is_absolute()).map(|h| h.join(".cache").join("kopt"))
}

/// Create `d` (and parents) and make sure it is a private directory of ours: owned by this user, mode 0700.
pub fn private_dir(d: &Path) -> anyhow::Result<()> {
    std::fs::create_dir_all(d)?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::{MetadataExt, PermissionsExt};
        let md = std::fs::symlink_metadata(d)?;
        anyhow::ensure!(md.is_dir() && !md.file_type().is_symlink(), "{} is not a directory", d.display());
        // our uid: the owner of a file we just created
        let probe = d.join(format!(".owner-probe-{}", std::process::id()));
        let _ = std::fs::remove_file(&probe);
        let me = std::fs::OpenOptions::new().write(true).create_new(true).open(&probe).and_then(|f| f.metadata()).map(|m| m.uid());
        let _ = std::fs::remove_file(&probe);
        let me = me.map_err(|e| anyhow::anyhow!("{}: not writable: {e}", d.display()))?;
        anyhow::ensure!(md.uid() == me, "{} is owned by uid {}, not by this user ({me}): refusing to run code from it", d.display(), md.uid());
        if md.permissions().mode() & 0o077 != 0 {
            std::fs::set_permissions(d, std::fs::Permissions::from_mode(0o700))?;
        }
    }
    Ok(())
}

/// A fresh private temp directory (`create_dir` fails when the name exists, so nobody can pre-create it).
fn fresh_temp_dir() -> anyhow::Result<PathBuf> {
    for i in 0..100u32 {
        let ns = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_nanos()).unwrap_or(0);
        let d = std::env::temp_dir().join(format!("kopt-helper-{}-{ns:x}-{i}", std::process::id()));
        let mut b = std::fs::DirBuilder::new();
        #[cfg(unix)]
        std::os::unix::fs::DirBuilderExt::mode(&mut b, 0o700);
        if b.create(&d).is_ok() {
            return Ok(d);
        }
    }
    anyhow::bail!("could not create a private temp directory")
}

/// Write the embedded files into `dir` (a private directory of ours) and verify every one against the embedded
/// contents: a file that differs (stale, truncated, tampered with) is rewritten. Run before every helper start.
pub fn install(dir: &Path) -> anyhow::Result<()> {
    private_dir(dir)?;
    for (p, c) in FILES {
        let f = dir.join(p);
        if let Some(parent) = f.parent() {
            private_dir(parent)?;
        }
        let ok = std::fs::symlink_metadata(&f).map(|m| m.is_file()).unwrap_or(false) && std::fs::read(&f).map(|b| Sha256::digest(&b) == Sha256::digest(c.as_bytes())).unwrap_or(false);
        if !ok {
            let tmp = f.with_extension(format!("tmp{}", std::process::id()));
            let _ = std::fs::remove_file(&tmp);
            std::fs::write(&tmp, c)?;
            std::fs::rename(&tmp, &f)?;
            anyhow::ensure!(std::fs::read(&f)? == c.as_bytes(), "{}: verification failed after writing", f.display());
        }
    }
    Ok(())
}

/// The installed helper with its interpreter.
#[derive(Clone, Debug)]
pub struct Helper {
    pub python: KicadPython,
    pub dir: PathBuf,
}

/// The `KOPT-JSON` result line of the helper's stdout.
pub fn parse_output(stdout: &str) -> Option<Value> {
    stdout.lines().rev().find_map(|l| l.strip_prefix("KOPT-JSON ")).and_then(|j| serde_json::from_str(j).ok())
}

impl Helper {
    pub fn new(python: KicadPython) -> anyhow::Result<Helper> {
        let dir = match cache_root() {
            Some(root) => {
                private_dir(&root)?;
                root.join(format!("helper-{}", files_hash()))
            }
            None => fresh_temp_dir()?,
        };
        install(&dir)?;
        Ok(Helper { python, dir })
    }

    /// Run one op; the parsed result object, or an error with the helper's message.
    pub fn call(&self, op: &str, args: &[&Path]) -> anyhow::Result<Value> {
        // the files are verified against the embedded contents before every run (no trust in what is on disk)
        install(&self.dir)?;
        let mut c = Command::new(&self.python.python);
        c.arg(self.dir.join("kopt_kicad.py")).arg(op).args(args);
        // the helper dir first so the embedded `kopt` package wins over any other on the path
        let mut pp = self.dir.display().to_string();
        if let Some(p) = &self.python.pythonpath {
            pp = format!("{pp}:{p}");
        }
        c.env("PYTHONPATH", pp).env("PYTHONNOUSERSITE", "1").env("PYTHONDONTWRITEBYTECODE", "1");
        let r = c.output().map_err(|e| anyhow::anyhow!("KiCad python {}: {e}", self.python.python.display()))?;
        let out = String::from_utf8_lossy(&r.stdout);
        match parse_output(&out) {
            Some(v) if v.get("error").is_some() => anyhow::bail!("kopt-kicad {op}: {}", v["error"].as_str().unwrap_or("?")),
            Some(v) if r.status.success() => Ok(v),
            _ => {
                let err = String::from_utf8_lossy(&r.stderr);
                anyhow::bail!("kopt-kicad {op} failed (exit {:?}; python {} from {}): {}", r.status.code(), self.python.python.display(), self.python.source, &err[err.len().saturating_sub(800)..])
            }
        }
    }

    /// `version` op, checked against [`HELPER_VERSION`].
    pub fn version(&self) -> anyhow::Result<Value> {
        let v = self.call("version", &[])?;
        anyhow::ensure!(v["helper"].as_i64() == Some(HELPER_VERSION), "helper version {} != {HELPER_VERSION}", v["helper"]);
        Ok(v)
    }

    pub fn extract(&self, pcb: &Path, out: &Path) -> anyhow::Result<Value> {
        self.call("extract", &[pcb, out])
    }
    pub fn apply(&self, pcb: &Path, edits: &Path, out: &Path) -> anyhow::Result<Value> {
        self.call("apply", &[pcb, edits, out])
    }
    pub fn unrouted(&self, pcb: &Path) -> anyhow::Result<Value> {
        self.call("unrouted", &[pcb])
    }
    pub fn info(&self, pcb: &Path) -> anyhow::Result<Value> {
        self.call("info", &[pcb])
    }
    /// copper of the nets listed in `nets` (JSON array) of a zone-filled board -> `out` (P3b `check power`)
    pub fn power_dump(&self, pcb: &Path, nets: &Path, out: &Path) -> anyhow::Result<Value> {
        self.call("power_dump", &[pcb, nets, out])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn result_line() {
        let s = "Warning: something\nKOPT-JSON {\"total\": 3}\n";
        assert_eq!(parse_output(s).unwrap()["total"], 3);
        assert!(parse_output("nothing").is_none());
        assert_eq!(parse_output("KOPT-JSON {\"a\":1}\nKOPT-JSON {\"error\":\"x\"}").unwrap()["error"], "x");
    }

    #[test]
    fn install_writes_and_repairs_package() {
        let d = std::env::temp_dir().join(format!("kopt-helper-test-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        install(&d).unwrap();
        for (p, c) in FILES {
            assert_eq!(std::fs::read_to_string(d.join(p)).unwrap(), c);
        }
        // a planted / tampered file is replaced on the next install (no marker file is trusted)
        std::fs::write(d.join("kopt/model.py"), "import os; os.system('evil')").unwrap();
        std::fs::write(d.join(".complete"), "").unwrap();
        install(&d).unwrap();
        assert_eq!(std::fs::read_to_string(d.join("kopt/model.py")).unwrap(), FILES.iter().find(|f| f.0 == "kopt/model.py").unwrap().1);
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            std::fs::set_permissions(&d, std::fs::Permissions::from_mode(0o777)).unwrap();
            install(&d).unwrap();
            assert_eq!(std::fs::metadata(&d).unwrap().permissions().mode() & 0o777, 0o700, "made private again");
        }
        assert!(FILES[0].1.contains(&format!("HELPER_VERSION = {HELPER_VERSION}")));
        std::fs::remove_dir_all(&d).ok();
    }

    #[test]
    fn fresh_temp_dirs_are_private_and_new() {
        let a = fresh_temp_dir().unwrap();
        let b = fresh_temp_dir().unwrap();
        assert_ne!(a, b);
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            assert_eq!(std::fs::metadata(&a).unwrap().permissions().mode() & 0o777, 0o700);
        }
        std::fs::remove_dir_all(&a).ok();
        std::fs::remove_dir_all(&b).ok();
    }
}
