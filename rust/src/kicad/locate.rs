//! Finding KiCad's tools: `kicad-cli` and a Python that can `import pcbnew`.
//!
//! **kicad-cli**, first hit wins:
//! 1. `--kicad-cli PATH` (CLI flag), then `[kicad] cli` in kopt.toml;
//! 2. `$KICAD_CLI`, then `$KOPT_KICAD_CLI` (set by the kopt flake's dev shell);
//! 3. `kicad-cli` on `PATH`;
//! 4. platform installs: `/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli`, `C:\Program Files\KiCad\<ver>\bin\kicad-cli.exe`;
//! 5. nix: a `kicad-small-10.*` / `kicad-10.*` wrapper already in `/nix/store` (newest version), else
//!    `nix build nixpkgs#kicad-small --no-link --print-out-paths` (one call, no `nix shell` probing: that has hung).
//!
//! **KiCad's Python** (for the `kopt-kicad.py` helper), first hit wins:
//! 1. `--kicad-python PATH`, then `[kicad] python` (with `[kicad] pythonpath`);
//! 2. `$KICAD_PYTHON` (+ `$KICAD_PYTHONPATH`), then `$KOPT_KICAD_PY` / `$KOPT_BOARD_PY` (kopt flake env; their
//!    `PYTHONPATH` comes from the environment);
//! 3. derived from the kicad-cli found above: KiCad's nix wrapper exports a `PYTHONPATH` that contains
//!    `_pcbnew.so`; the interpreter is the `python3.X` whose `libpython3.X.so` that `_pcbnew.so` links to (`ldd`).
//!    pcbnew is not wrapped on nix, so `python3 -c 'import pcbnew'` alone does not work there;
//! 4. KiCad's bundled interpreter (macOS `KiCad.app/Contents/Frameworks/Python.framework/.../python3`, Windows
//!    `bin\python.exe` next to kicad-cli);
//! 5. `python3` on PATH (works when pcbnew is installed system-wide, e.g. Debian/Ubuntu KiCad packages).
use std::path::{Path, PathBuf};

/// Where a tool came from (reported by `kopt inspect --tools` and in `--json` output).
#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub struct Found {
    pub path: PathBuf,
    pub source: String,
}

/// A Python interpreter that can import pcbnew, with the PYTHONPATH it needs.
#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub struct KicadPython {
    pub python: PathBuf,
    pub pythonpath: Option<String>,
    pub source: String,
}

/// Explicit settings (CLI flags, then the config's `[kicad]`).
#[derive(Clone, Debug, Default)]
pub struct Hints {
    pub cli: Option<PathBuf>,
    pub python: Option<PathBuf>,
    pub pythonpath: Option<String>,
}

/// Environment access, injectable for tests.
pub trait Env {
    fn var(&self, k: &str) -> Option<String>;
    fn which(&self, exe: &str) -> Option<PathBuf>;
    fn nix_store_glob(&self) -> Vec<PathBuf>;
    fn nix_build(&self) -> Option<PathBuf>;
    fn exists(&self, p: &Path) -> bool;
}

/// The real environment.
pub struct SysEnv;

impl Env for SysEnv {
    fn var(&self, k: &str) -> Option<String> {
        std::env::var(k).ok().filter(|s| !s.is_empty())
    }
    fn which(&self, exe: &str) -> Option<PathBuf> {
        which(exe)
    }
    fn nix_store_glob(&self) -> Vec<PathBuf> {
        let Ok(rd) = std::fs::read_dir("/nix/store") else { return vec![] };
        rd.flatten()
            .filter_map(|e| {
                let n = e.file_name().to_string_lossy().to_string();
                let rest = n.get(33..)?; // "<32 hash>-"
                (rest.starts_with("kicad-small-10.") || rest.starts_with("kicad-10.")).then(|| e.path().join("bin/kicad-cli"))
            })
            .filter(|p| is_exec(p))
            .collect()
    }
    fn nix_build(&self) -> Option<PathBuf> {
        which("nix")?;
        let out = std::process::Command::new("nix").args(["build", "nixpkgs#kicad-small", "--no-link", "--print-out-paths"]).output().ok()?;
        String::from_utf8_lossy(&out.stdout).split_whitespace().map(|p| PathBuf::from(p).join("bin/kicad-cli")).find(|p| is_exec(p))
    }
    fn exists(&self, p: &Path) -> bool {
        p.exists()
    }
}

fn is_exec(p: &Path) -> bool {
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        p.metadata().map(|m| m.is_file() && m.permissions().mode() & 0o111 != 0).unwrap_or(false)
    }
    #[cfg(not(unix))]
    {
        p.is_file()
    }
}

/// An explicitly named executable must be an absolute path (a relative one would resolve against the CWD).
fn absolute(what: &str, p: &str) -> anyhow::Result<PathBuf> {
    let pb = PathBuf::from(p);
    anyhow::ensure!(pb.is_absolute(), "{what} = {p:?}: must be an absolute path");
    Ok(pb)
}

/// `exe` on PATH.
pub fn which(exe: &str) -> Option<PathBuf> {
    let path = std::env::var_os("PATH")?;
    let exts: &[&str] = if cfg!(windows) { &["", ".exe", ".cmd", ".bat"] } else { &[""] };
    std::env::split_paths(&path).flat_map(|d| exts.iter().map(move |x| d.join(format!("{exe}{x}")))).find(|p| is_exec(p))
}

/// Order nix store kicad-cli paths: highest version, kicad-small before kicad at equal versions.
fn newest(mut v: Vec<PathBuf>) -> Option<PathBuf> {
    let key = |p: &PathBuf| -> (Vec<u64>, bool) {
        let n = p.parent().and_then(|b| b.parent()).and_then(|d| d.file_name()).map(|s| s.to_string_lossy().to_string()).unwrap_or_default();
        let ver = n.rsplit('-').next().unwrap_or("");
        (ver.split('.').map(|x| x.parse().unwrap_or(0)).collect(), n.contains("kicad-small-"))
    };
    v.sort_by_key(key);
    v.pop()
}

/// Locate kicad-cli (module docs for the order).
pub fn kicad_cli(h: &Hints, env: &dyn Env) -> anyhow::Result<Found> {
    let f = |p: PathBuf, s: &str| Found { path: p, source: s.into() };
    if let Some(p) = &h.cli {
        return Ok(f(absolute("kicad-cli", &p.to_string_lossy())?, "flag/config"));
    }
    for k in ["KICAD_CLI", "KOPT_KICAD_CLI"] {
        if let Some(v) = env.var(k) {
            return Ok(f(absolute(k, &v)?, &format!("${k}")));
        }
    }
    if let Some(p) = env.which("kicad-cli") {
        return Ok(f(p, "PATH"));
    }
    for p in ["/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli", r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe", r"C:\Program Files\KiCad\9.0\bin\kicad-cli.exe"] {
        if env.exists(Path::new(p)) {
            return Ok(f(p.into(), "install"));
        }
    }
    if let Some(p) = newest(env.nix_store_glob()) {
        return Ok(f(p, "nix store"));
    }
    if let Some(p) = env.nix_build() {
        return Ok(f(p, "nix build nixpkgs#kicad-small"));
    }
    anyhow::bail!("kicad-cli not found: install KiCad 10, put kicad-cli on PATH, or set KICAD_CLI (or [kicad] cli in kopt.toml)")
}

/// The `PYTHONPATH` a KiCad nix wrapper script exports (`export PYTHONPATH='...'`).
pub fn wrapper_pythonpath(script: &str) -> Option<String> {
    let i = script.find("PYTHONPATH='")? + "PYTHONPATH='".len();
    let j = script[i..].find('\'')?;
    Some(script[i..i + j].to_string())
}

/// `python3.X` from `ldd _pcbnew.so` output: the interpreter next to the linked libpython.
pub fn python_from_ldd(ldd: &str) -> Option<PathBuf> {
    for l in ldd.lines() {
        let l = l.trim();
        if !l.starts_with("libpython3.") {
            continue;
        }
        let ver = l.strip_prefix("libpython")?.split(".so").next()?.to_string(); // "3.14"
        let target = l.split("=>").nth(1)?.split_whitespace().next()?;
        let lib = Path::new(target);
        let prefix = lib.parent()?.parent()?;
        return Some(prefix.join("bin").join(format!("python{ver}")));
    }
    None
}

/// Locate KiCad's Python (module docs for the order). `cli`: the located kicad-cli, for the derived interpreter.
pub fn kicad_python(h: &Hints, cli: Option<&Path>, env: &dyn Env) -> anyhow::Result<KicadPython> {
    if let Some(p) = &h.python {
        return Ok(KicadPython { python: absolute("kicad python", &p.to_string_lossy())?, pythonpath: h.pythonpath.clone(), source: "flag/config".into() });
    }
    if let Some(p) = env.var("KICAD_PYTHON") {
        return Ok(KicadPython { python: absolute("KICAD_PYTHON", &p)?, pythonpath: env.var("KICAD_PYTHONPATH"), source: "$KICAD_PYTHON".into() });
    }
    for k in ["KOPT_KICAD_PY", "KOPT_BOARD_PY"] {
        if let Some(p) = env.var(k) {
            return Ok(KicadPython { python: absolute(k, &p)?, pythonpath: env.var("PYTHONPATH"), source: format!("${k}") });
        }
    }
    if let Some(cli) = cli {
        if let Some(k) = derive_from_wrapper(cli) {
            return Ok(k);
        }
        // KiCad's bundled interpreters
        let bundled = [
            cli.parent().map(|d| d.join("python.exe")),
            cli.parent().and_then(|d| d.parent()).map(|c| c.join("Frameworks/Python.framework/Versions/Current/bin/python3")),
        ];
        for p in bundled.into_iter().flatten() {
            if env.exists(&p) {
                return Ok(KicadPython { python: p, pythonpath: None, source: "KiCad bundle".into() });
            }
        }
    }
    if let Some(p) = env.which("python3") {
        return Ok(KicadPython { python: p, pythonpath: None, source: "PATH (python3)".into() });
    }
    anyhow::bail!("no Python with pcbnew found: set KICAD_PYTHON (+ KICAD_PYTHONPATH) or [kicad] python in kopt.toml")
}

/// KiCad's nix wrapper: its PYTHONPATH holds `_pcbnew.so`; the interpreter is the one libpython it links to.
fn derive_from_wrapper(cli: &Path) -> Option<KicadPython> {
    let text = std::fs::read(cli).ok()?;
    if text.len() > 1 << 20 {
        return None; // a binary, not a wrapper script
    }
    let pp = wrapper_pythonpath(&String::from_utf8_lossy(&text))?;
    let so = pp.split(':').map(|d| Path::new(d).join("_pcbnew.so")).find(|p| p.exists())?;
    let out = std::process::Command::new("ldd").arg(&so).output().ok()?;
    let py = python_from_ldd(&String::from_utf8_lossy(&out.stdout))?;
    py.exists().then(|| KicadPython { python: py, pythonpath: Some(pp), source: format!("derived from {}", cli.display()) })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

    #[derive(Default)]
    struct Fake {
        vars: HashMap<String, String>,
        path: HashMap<String, PathBuf>,
        store: Vec<PathBuf>,
        built: Option<PathBuf>,
    }
    impl Env for Fake {
        fn var(&self, k: &str) -> Option<String> {
            self.vars.get(k).cloned()
        }
        fn which(&self, e: &str) -> Option<PathBuf> {
            self.path.get(e).cloned()
        }
        fn nix_store_glob(&self) -> Vec<PathBuf> {
            self.store.clone()
        }
        fn nix_build(&self) -> Option<PathBuf> {
            self.built.clone()
        }
        fn exists(&self, _: &Path) -> bool {
            false
        }
    }

    #[test]
    fn cli_order() {
        let mut e = Fake { built: Some("/nix/store/b-kicad-small-10.0.8/bin/kicad-cli".into()), ..Default::default() };
        let h = Hints::default();
        assert_eq!(kicad_cli(&h, &e).unwrap().source, "nix build nixpkgs#kicad-small");
        e.store = vec!["/nix/store/aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa-kicad-10.0.7/bin/kicad-cli".into(), "/nix/store/bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb-kicad-small-10.0.8/bin/kicad-cli".into(), "/nix/store/cccccccccccccccccccccccccccccccc-kicad-10.0.8/bin/kicad-cli".into()];
        let f = kicad_cli(&h, &e).unwrap();
        assert_eq!(f.source, "nix store");
        assert!(f.path.to_string_lossy().contains("kicad-small-10.0.8"), "{:?}", f.path);
        e.path.insert("kicad-cli".into(), "/usr/bin/kicad-cli".into());
        assert_eq!(kicad_cli(&h, &e).unwrap().path, PathBuf::from("/usr/bin/kicad-cli"));
        e.vars.insert("KOPT_KICAD_CLI".into(), "/flake/kicad-cli".into());
        assert_eq!(kicad_cli(&h, &e).unwrap().source, "$KOPT_KICAD_CLI");
        e.vars.insert("KICAD_CLI".into(), "/env/kicad-cli".into());
        assert_eq!(kicad_cli(&h, &e).unwrap().path, PathBuf::from("/env/kicad-cli"));
        let h = Hints { cli: Some("/flag/kicad-cli".into()), ..Default::default() };
        assert_eq!(kicad_cli(&h, &e).unwrap().path, PathBuf::from("/flag/kicad-cli"));
        // relative executables are refused (they would run whatever is in the current directory)
        assert!(kicad_cli(&Hints { cli: Some("kicad-cli".into()), ..Default::default() }, &e).is_err());
        e.vars.insert("KICAD_CLI".into(), "./kicad-cli".into());
        assert!(kicad_cli(&Hints::default(), &e).is_err());
        assert!(kicad_cli(&Hints::default(), &Fake::default()).is_err());
    }

    #[test]
    fn python_order() {
        let mut e = Fake::default();
        e.path.insert("python3".into(), "/usr/bin/python3".into());
        assert_eq!(kicad_python(&Hints::default(), None, &e).unwrap().source, "PATH (python3)");
        e.vars.insert("KOPT_BOARD_PY".into(), "/flake/python3".into());
        e.vars.insert("PYTHONPATH".into(), "/kicad/site".into());
        let k = kicad_python(&Hints::default(), None, &e).unwrap();
        assert_eq!((k.python, k.pythonpath.as_deref()), (PathBuf::from("/flake/python3"), Some("/kicad/site")));
        e.vars.insert("KICAD_PYTHON".into(), "/k/python".into());
        e.vars.insert("KICAD_PYTHONPATH".into(), "/k/pp".into());
        let k = kicad_python(&Hints::default(), None, &e).unwrap();
        assert_eq!((k.python, k.pythonpath.as_deref()), (PathBuf::from("/k/python"), Some("/k/pp")));
        let h = Hints { python: Some("/f/py".into()), pythonpath: Some("/f/pp".into()), ..Default::default() };
        assert_eq!(kicad_python(&h, None, &e).unwrap().python, PathBuf::from("/f/py"));
    }

    #[test]
    fn wrapper_and_ldd_parsing() {
        let w = "#! /nix/store/x-bash/bin/bash -e\nexport PYTHONPATH='/nix/store/k-kicad-base-10.0.8/lib/python3.14/site-packages:/nix/store/w/site'\nexec \"/nix/store/k/bin/kicad-cli\"  \"$@\"\n";
        assert_eq!(wrapper_pythonpath(w).as_deref(), Some("/nix/store/k-kicad-base-10.0.8/lib/python3.14/site-packages:/nix/store/w/site"));
        assert_eq!(wrapper_pythonpath("#!/bin/sh\nexec kicad-cli"), None);
        let ldd = "\tlinux-vdso.so.1 (0x00007ffd)\n\tlibpython3.14.so.1.0 => /nix/store/p-python3-3.14.10-env/lib/libpython3.14.so.1.0 (0x0000724178000000)\n";
        assert_eq!(python_from_ldd(ldd), Some(PathBuf::from("/nix/store/p-python3-3.14.10-env/bin/python3.14")));
        assert_eq!(python_from_ldd("libc.so.6 => /lib/libc.so.6"), None);
    }
}
