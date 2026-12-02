//! Grep gate for the library and binary sources: non-test code names no single board and no machine path.
//! Board specifics belong in kopt.toml, CLI flags or test data; `#[cfg(test)]` items may name corpus boards.

use std::path::{Path, PathBuf};

fn rust_files(dir: &Path, out: &mut Vec<PathBuf>) {
    for e in std::fs::read_dir(dir).unwrap().flatten() {
        let p = e.path();
        if p.is_dir() {
            rust_files(&p, out);
        } else if p.extension().is_some_and(|x| x == "rs") {
            out.push(p);
        }
    }
}

/// The lines of `text` outside `#[cfg(test)]` items: an item ends at the first `}` line with the attribute's
/// indentation.
fn non_test_lines(text: &str) -> Vec<(usize, &str)> {
    let mut out = vec![];
    let mut skip_until: Option<String> = None;
    for (i, line) in text.lines().enumerate() {
        if let Some(end) = &skip_until {
            if line == end {
                skip_until = None;
            }
            continue;
        }
        let t = line.trim_start();
        if t.starts_with("#[cfg(test)]") {
            let indent = &line[..line.len() - t.len()];
            skip_until = Some(format!("{indent}}}"));
            continue;
        }
        out.push((i + 1, line));
    }
    out
}

#[test]
fn non_test_code_has_no_board_or_machine_literals() {
    let src = Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
    let mut files = vec![];
    rust_files(&src, &mut files);
    files.sort();
    assert!(files.len() > 20, "found the sources");
    let mut bad = vec![];
    for f in &files {
        let text = std::fs::read_to_string(f).unwrap();
        for (n, line) in non_test_lines(&text) {
            let code = line.split("//").next().unwrap_or("");
            for (pat, why) in [("\"rex", "rex board literal"), (concat!("/hom", "e/"), "home path"), (concat!("/nix/", "store/"), "nix store path")] {
                if code.contains(pat) {
                    bad.push(format!("{}:{n}: {why}: {}", f.strip_prefix(&src).unwrap().display(), line.trim()));
                }
            }
        }
    }
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

#[test]
fn cfg_test_items_are_skipped() {
    let t = "a\n#[cfg(test)]\nmod tests {\n    \"rex\"\n}\nb\n    #[cfg(test)]\n    fn x() {\n    }\nc\n";
    let v: Vec<&str> = non_test_lines(t).into_iter().map(|x| x.1).collect();
    assert_eq!(v, vec!["a", "b", "c"]);
}

/// Every file of the tracked trees (rust/, plugins/, scripts/, bin/, docs/,
/// the README and the changelog) name no machine path (home directories, home-relative checkouts, nix store hashes)
/// and no e-mail address. The patterns are assembled so that this file does not match itself.
#[test]
fn tree_has_no_machine_paths_or_emails() {
    let repo = Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
    let pats: Vec<(regex::Regex, &str)> = vec![
        (regex::Regex::new(concat!("/hom", "e/")).unwrap(), "home path"),
        (regex::Regex::new(concat!(r"(?:~|\$HOME)/sr", "c/")).unwrap(), "home-relative checkout path"),
        (regex::Regex::new(concat!("/nix/", "store/([a-z0-9]{32})")).unwrap(), "nix store hash"),
        (regex::Regex::new(concat!("jvishnefsk", "e@|[A-Za-z0-9._%+-]+@gmai", r"l\.com")).unwrap(), "email address"),
    ];
    let mut files = vec![];
    for top in ["rust/src", "rust/tests", "rust/kicad-helper", "rust/build.rs", "rust/Cargo.toml", "plugins", "scripts", "bin", "docs", "README.md", "CHANGELOG.md", "flake.nix"] {
        let p = repo.join(top);
        if p.is_file() {
            files.push(p);
        } else if p.is_dir() {
            walk(&p, &mut files);
        }
    }
    assert!(files.len() > 50, "found the trees");
    let mut bad = vec![];
    for f in &files {
        let Ok(text) = std::fs::read_to_string(f) else { continue };
        for (n, line) in text.lines().enumerate() {
            for (rx, why) in &pats {
                for c in rx.captures_iter(line) {
                    // placeholder store paths in tests ("/nix/store/aaaa...-kicad") are not machine paths
                    if c.get(1).is_some_and(|h| h.as_str().chars().all(|ch| Some(ch) == h.as_str().chars().next())) {
                        continue;
                    }
                    bad.push(format!("{}:{}: {why}: {}", f.strip_prefix(&repo).unwrap_or(f).display(), n + 1, line.trim()));
                }
            }
        }
    }
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

fn walk(dir: &Path, out: &mut Vec<PathBuf>) {
    for e in std::fs::read_dir(dir).unwrap().flatten() {
        let p = e.path();
        let name = p.file_name().map(|s| s.to_string_lossy().to_string()).unwrap_or_default();
        if p.is_dir() {
            if !matches!(name.as_str(), "target" | "__pycache__" | ".pytest_cache" | "dist") {
                walk(&p, out);
            }
        } else if !matches!(p.extension().and_then(|x| x.to_str()), Some("png" | "zip" | "so")) {
            out.push(p);
        }
    }
}
