//! Shared CLI plumbing: config discovery, the KiCad handle, output.
use std::path::Path;

use super::Global;
use crate::config::Config;
use crate::kicad::Kicad;

/// The config of a command on `board`: `--config`, else `<board dir>/kopt.toml`, else the defaults; validated.
/// An auto-discovered project config is not trusted to name programs: its `[kicad]` tool keys are dropped with a
/// warning unless `--trust-project-config`.
pub fn load_config(g: &Global, board: Option<&Path>) -> anyhow::Result<Config> {
    let p = crate::config::discover(g.config.as_deref(), board);
    let mut c = Config::load(p.as_deref())?;
    if g.config.is_none() && !g.trust_project_config {
        let removed = c.strip_untrusted();
        if !removed.is_empty() {
            eprintln!(
                "kopt: warning: ignoring {} from the project config {} (it names programs to run; pass --config FILE or --trust-project-config, or set them in {})",
                removed.join(", "),
                c.path.as_deref().unwrap_or("?"),
                crate::config::user_config_path().map(|p| p.display().to_string()).unwrap_or_else(|| "~/.config/kopt/config.toml".into())
            );
        }
    }
    c.validate().map_err(|e| anyhow::anyhow!("{}: {e:#}", c.path.clone().unwrap_or_else(|| "kopt.toml".into())))?;
    Ok(c)
}

/// The KiCad handle. Tool locations, first hit: `--kicad-cli` / `--kicad-python` (made absolute), the trusted
/// config's `[kicad]`, the environment (`KICAD_CLI`, ...: see `kicad::locate`), the user config's `[kicad]`, then
/// discovery.
pub fn kicad(g: &Global, cfg: &Config) -> Kicad {
    let abs = |p: &Option<std::path::PathBuf>| p.as_ref().map(|x| std::path::absolute(x).unwrap_or_else(|_| x.clone()));
    let mut k = cfg.kicad.clone();
    match crate::config::user_kicad() {
        Ok(u) => {
            let env = |vs: &[&str]| vs.iter().any(|v| std::env::var_os(v).map(|s| !s.is_empty()).unwrap_or(false));
            if k.cli.is_none() && !env(&["KICAD_CLI", "KOPT_KICAD_CLI"]) {
                k.cli = u.cli;
            }
            if k.python.is_none() && !env(&["KICAD_PYTHON", "KOPT_KICAD_PY", "KOPT_BOARD_PY"]) {
                k.python = u.python;
                k.pythonpath = k.pythonpath.or(u.pythonpath);
            }
        }
        Err(e) => eprintln!("kopt: warning: user config ignored: {e:#}"),
    }
    Kicad::from_flags(abs(&g.kicad_cli), abs(&g.kicad_python), &k)
}

/// Progress line on stderr (not with `--quiet`).
pub fn say(g: &Global, msg: impl AsRef<str>) {
    if !g.quiet {
        eprintln!("kopt: {}", msg.as_ref());
    }
}

/// A registered command of a later phase: message, exit 2.
pub fn not_yet(g: &Global, cmd: &str, phase: &str) -> i32 {
    if g.json {
        println!("{}", serde_json::json!({"status": "not_implemented", "command": cmd, "phase": phase}));
    }
    eprintln!("kopt {cmd}: not yet implemented ({phase})");
    2
}

pub fn write_json(p: &Path, v: &impl serde::Serialize) -> anyhow::Result<()> {
    if let Some(d) = p.parent().filter(|d| !d.as_os_str().is_empty()) {
        std::fs::create_dir_all(d)?;
    }
    std::fs::write(p, serde_json::to_vec_pretty(v)?)?;
    Ok(())
}

/// `60`, `60s`, `2m`, `1.5h` -> seconds.
pub fn parse_duration(s: &str) -> Result<f64, String> {
    let s = s.trim();
    let (num, mul) = match s.chars().last() {
        Some('s') => (&s[..s.len() - 1], 1.0),
        Some('m') => (&s[..s.len() - 1], 60.0),
        Some('h') => (&s[..s.len() - 1], 3600.0),
        _ => (s, 1.0),
    };
    let v: f64 = num.trim().parse().map_err(|_| format!("{s}: a duration such as 90, 60s, 2m or 1h"))?;
    if v.is_nan() || v <= 0.0 {
        return Err(format!("{s}: must be positive"));
    }
    Ok(v * mul)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A project kopt.toml found next to the board cannot name programs (security review, P2).
    #[test]
    fn discovered_project_config_cannot_name_programs() {
        let d = std::env::temp_dir().join(format!("kopt-trust-{}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        std::fs::write(d.join("kopt.toml"), "[kicad]\ncli = '/tmp/evil'\npython = '/tmp/evil-py'\n[route]\npreset = 'fast'\n").unwrap();
        let b = d.join("b.kicad_pcb");
        let c = load_config(&Global::default(), Some(&b)).unwrap();
        assert_eq!((c.kicad.cli.as_deref(), c.kicad.python.as_deref()), (None, None));
        assert_eq!(c.route.preset, "fast");
        let c = load_config(&Global { trust_project_config: true, ..Default::default() }, Some(&b)).unwrap();
        assert_eq!(c.kicad.cli.as_deref(), Some("/tmp/evil"));
        let c = load_config(&Global { config: Some(d.join("kopt.toml")), ..Default::default() }, Some(&b)).unwrap();
        assert_eq!(c.kicad.python.as_deref(), Some("/tmp/evil-py"), "an explicit --config is trusted");
        std::fs::remove_dir_all(&d).ok();
    }

    #[test]
    fn durations() {
        assert_eq!(parse_duration("60s"), Ok(60.0));
        assert_eq!(parse_duration("90"), Ok(90.0));
        assert_eq!(parse_duration("2m"), Ok(120.0));
        assert_eq!(parse_duration("1.5h"), Ok(5400.0));
        assert!(parse_duration("soon").is_err());
        assert!(parse_duration("0s").is_err());
    }
}
