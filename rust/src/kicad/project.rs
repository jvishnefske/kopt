//! Board files on disk: staging copies (board + `.kicad_pro` + `.kicad_dru`, same stem: E68), KiCad lock files
//! (E43), backups and atomic writes. Ports `kopt/project.py` (`resolve`, `copy_project`) and the `stage_board`
//! helpers of `scripts/zoo_truth.py` / `scripts/truth_score.py`.
use std::path::{Path, PathBuf};

/// A KiCad board path: `x.kicad_pcb`, or a project (`x.kicad_pro`) / directory with exactly one `.kicad_pro`.
pub fn resolve_board(p: &Path) -> anyhow::Result<PathBuf> {
    let p = if p.is_dir() {
        let pros: Vec<PathBuf> = std::fs::read_dir(p)?.flatten().map(|e| e.path()).filter(|x| x.extension().map(|e| e == "kicad_pro").unwrap_or(false)).collect();
        anyhow::ensure!(pros.len() == 1, "{}: expected exactly one .kicad_pro, found {}", p.display(), pros.len());
        pros[0].with_extension("kicad_pcb")
    } else if p.extension().map(|e| e == "kicad_pro").unwrap_or(false) {
        p.with_extension("kicad_pcb")
    } else {
        p.to_path_buf()
    };
    // pcbnew picks its reader by extension: `x.kicad_pcb.bak` loads as None and the zone filler then segfaults (E11)
    anyhow::ensure!(p.extension().map(|e| e == "kicad_pcb").unwrap_or(false), "not a .kicad_pcb path (KiCad would not load it): {}", p.display());
    anyhow::ensure!(p.is_file(), "board not found: {}", p.display());
    Ok(p)
}

/// Files that go with a board for DRC / parity: `.kicad_pro`, `.kicad_dru` (always) and, with `schematic`, the
/// schematic sheets, symbol / footprint tables and local libraries.
fn companions(board: &Path, schematic: bool) -> Vec<PathBuf> {
    let dir = board.parent().unwrap_or(Path::new("."));
    let stem = board.file_stem().map(|s| s.to_string_lossy().to_string()).unwrap_or_default();
    let mut v: Vec<PathBuf> = ["kicad_pro", "kicad_dru"].iter().map(|e| dir.join(format!("{stem}.{e}"))).filter(|p| p.is_file()).collect();
    if schematic {
        if let Ok(rd) = std::fs::read_dir(dir) {
            for e in rd.flatten() {
                let p = e.path();
                let n = e.file_name().to_string_lossy().to_string();
                let ext = p.extension().map(|x| x.to_string_lossy().to_string()).unwrap_or_default();
                let file = p.is_file() && (["kicad_sch", "kicad_sym"].contains(&ext.as_str()) || n == "sym-lib-table" || n == "fp-lib-table");
                if file || (p.is_dir() && ext == "pretty") {
                    v.push(p);
                }
            }
        }
    }
    v
}

fn copy_dir(src: &Path, dst: &Path) -> std::io::Result<()> {
    std::fs::create_dir_all(dst)?;
    for e in std::fs::read_dir(src)?.flatten() {
        let t = dst.join(e.file_name());
        if e.path().is_dir() {
            copy_dir(&e.path(), &t)?;
        } else {
            std::fs::copy(e.path(), t)?;
        }
    }
    Ok(())
}

/// Copy `board` into `dir` as `<name>.kicad_pcb` together with its `.kicad_pro` / `.kicad_dru` (renamed to
/// `<name>`; E68: without them DRC runs on default rules) and, with `schematic`, the schematic files for parity.
/// `project_of`: take the project files from this board's directory instead (a final board checked against the
/// live project, as `final_gate.py` does).
pub fn stage(board: &Path, project_of: Option<&Path>, dir: &Path, name: &str, schematic: bool) -> anyhow::Result<PathBuf> {
    std::fs::create_dir_all(dir)?;
    let dst = dir.join(format!("{name}.kicad_pcb"));
    // by content, not `fs::copy`: that keeps the input's mode, and a read-only input must still give a writable copy
    std::fs::read(board).and_then(|t| std::fs::write(&dst, t)).map_err(|e| anyhow::anyhow!("copy {}: {e}", board.display()))?;
    let src = project_of.unwrap_or(board);
    let stem = src.file_stem().map(|s| s.to_string_lossy().to_string()).unwrap_or_default();
    for c in companions(src, schematic) {
        let fname = c.file_name().map(|s| s.to_string_lossy().to_string()).unwrap_or_default();
        let ext = c.extension().map(|x| x.to_string_lossy().to_string()).unwrap_or_default();
        let target = if (ext == "kicad_pro" || ext == "kicad_dru") && fname == format!("{stem}.{ext}") {
            dir.join(format!("{name}.{ext}"))
        } else if ext == "kicad_sch" && fname == format!("{stem}.kicad_sch") {
            dir.join(format!("{name}.kicad_sch"))
        } else {
            dir.join(&fname)
        };
        if c.is_dir() {
            copy_dir(&c, &target)?;
        } else {
            std::fs::copy(&c, &target)?;
        }
    }
    Ok(dst)
}

/// KiCad's lock files for `target` (`~<file>.lck`, and the project's `~<stem>.kicad_pro.lck`): the board is open
/// in KiCad, and writing under it loses work (E43).
pub fn locks(target: &Path) -> Vec<PathBuf> {
    let dir = target.parent().map(|d| if d.as_os_str().is_empty() { Path::new(".") } else { d }).unwrap_or(Path::new("."));
    let stem = target.file_stem().map(|s| s.to_string_lossy().to_string()).unwrap_or_default();
    let Ok(rd) = std::fs::read_dir(dir) else { return vec![] };
    let mut v: Vec<PathBuf> = rd
        .flatten()
        .filter(|e| {
            let n = e.file_name().to_string_lossy().to_string();
            n.starts_with(&format!("~{stem}.")) && n.ends_with(".lck")
        })
        .map(|e| e.path())
        .collect();
    v.sort();
    v
}

/// Error when `target` is locked by KiCad, unless `force`.
pub fn check_lock(target: &Path, force: bool) -> anyhow::Result<()> {
    let l = locks(target);
    if !l.is_empty() && !force {
        anyhow::bail!("{} is open in KiCad (lock file {}): close it there or pass --force", target.display(), l[0].display());
    }
    Ok(())
}

/// Copy `src` over `dst` atomically (temp file in the same directory, then rename).
pub fn atomic_copy(src: &Path, dst: &Path) -> anyhow::Result<()> {
    let dir = dst.parent().filter(|d| !d.as_os_str().is_empty()).unwrap_or(Path::new("."));
    std::fs::create_dir_all(dir)?;
    let tmp = dir.join(format!(".{}.kopt-tmp", dst.file_name().map(|s| s.to_string_lossy().to_string()).unwrap_or_default()));
    std::fs::copy(src, &tmp)?;
    std::fs::rename(&tmp, dst)?;
    Ok(())
}

/// `x.kicad_pcb` -> `x.kicad_pcb.kopt-<unix seconds>.bak` (copy; returns its path).
pub fn backup(p: &Path) -> anyhow::Result<PathBuf> {
    let ts = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs()).unwrap_or(0);
    let b = PathBuf::from(format!("{}.kopt-{ts}.bak", p.display()));
    std::fs::copy(p, &b)?;
    Ok(b)
}

/// A scratch directory for one command (removed on drop unless kept).
pub struct Work {
    pub dir: PathBuf,
    pub keep: bool,
}

impl Work {
    pub fn new(explicit: Option<&Path>, keep: bool) -> anyhow::Result<Work> {
        let (dir, keep) = match explicit {
            Some(d) => (d.to_path_buf(), true),
            None => {
                let ns = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.subsec_nanos()).unwrap_or(0);
                (std::env::temp_dir().join(format!("kopt-{}-{ns:x}", std::process::id())), keep)
            }
        };
        std::fs::create_dir_all(&dir)?;
        Ok(Work { dir, keep })
    }
    pub fn path(&self, p: &str) -> PathBuf {
        self.dir.join(p)
    }
}

impl Drop for Work {
    fn drop(&mut self) {
        if !self.keep {
            let _ = std::fs::remove_dir_all(&self.dir);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tmp(n: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("kopt-proj-{n}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    #[test]
    fn stage_copies_project_files_renamed() {
        let d = tmp("stage");
        for (f, t) in [("b.kicad_pcb", "pcb"), ("b.kicad_pro", "pro"), ("b.kicad_dru", "dru"), ("b.kicad_sch", "sch"), ("sheet2.kicad_sch", "s2"), ("sym-lib-table", "t"), ("other.txt", "x")] {
            std::fs::write(d.join(f), t).unwrap();
        }
        let out = d.join("stage");
        let p = stage(&d.join("b.kicad_pcb"), None, &out, "board", false).unwrap();
        assert_eq!(std::fs::read_to_string(&p).unwrap(), "pcb");
        assert_eq!(std::fs::read_to_string(out.join("board.kicad_pro")).unwrap(), "pro");
        assert_eq!(std::fs::read_to_string(out.join("board.kicad_dru")).unwrap(), "dru");
        assert!(!out.join("board.kicad_sch").exists());
        let out2 = d.join("stage2");
        stage(&d.join("b.kicad_pcb"), None, &out2, "b", true).unwrap();
        for f in ["b.kicad_sch", "sheet2.kicad_sch", "sym-lib-table"] {
            assert!(out2.join(f).exists(), "{f}");
        }
        assert!(!out2.join("other.txt").exists());
        std::fs::remove_dir_all(&d).ok();
    }

    #[test]
    fn locks_and_resolve() {
        let d = tmp("lock");
        let b = d.join("r.kicad_pcb");
        std::fs::write(&b, "x").unwrap();
        std::fs::write(d.join("r.kicad_pro"), "x").unwrap();
        assert!(check_lock(&b, false).is_ok());
        std::fs::write(d.join("~r.kicad_pcb.lck"), "").unwrap();
        assert!(check_lock(&b, false).is_err());
        assert!(check_lock(&b, true).is_ok());
        assert!(locks(&d.join("other.kicad_pcb")).is_empty());
        assert_eq!(resolve_board(&d).unwrap(), b);
        assert_eq!(resolve_board(&d.join("r.kicad_pro")).unwrap(), b);
        std::fs::write(d.join("r.kicad_pcb.bak"), "x").unwrap();
        assert!(resolve_board(&d.join("r.kicad_pcb.bak")).is_err());
        let bk = backup(&b).unwrap();
        assert!(bk.to_string_lossy().contains(".kicad_pcb.kopt-"));
        atomic_copy(&bk, &d.join("n.kicad_pcb")).unwrap();
        assert_eq!(std::fs::read_to_string(d.join("n.kicad_pcb")).unwrap(), "x");
        std::fs::remove_dir_all(&d).ok();
    }

    #[test]
    fn work_dir_cleanup() {
        let p = {
            let w = Work::new(None, false).unwrap();
            assert!(w.dir.exists());
            w.dir.clone()
        };
        assert!(!p.exists());
    }
}
