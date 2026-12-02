//! Benchmark boards for the arena: a flat directory of model JSONs, or the corpus cache layout of
//! `corpus/fetch.py` (`corpus/README.md`):
//!
//! ```text
//! <cache>/index.json
//! <cache>/<split>/real/<name>/<ripped|half|reference>/<name>.model.json (+ .kicad_pcb, state.json)
//! <cache>/<split>/<project kind>/<name>/as-is/<name>.model.json   (any other directory, e.g. `rex`)
//! <cache>/<split>/synth/<group>/<board>.json  (+ <board>.ref.json, <board>.meta.json)
//! ```
//!
//! Board ids are `<name>@<state>`: real `ripped | half | ref`, project `as-is`, synthetic `start | ref`. Every board
//! has a state class for `--state`: `ripped` (no routing: real ripped, synthetic starts without pre-routed copper),
//! `half` (partly routed: real half, project as-is, synthetic `-partial` / `-congested` starts), `ref` (a complete
//! human or certified reference routing). A board with a reference routing (real ripped / half: the reference
//! state; synthetic: `.ref.json`) carries its model path, for the gap to the reference.

use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

#[derive(Clone, Debug, Serialize, Deserialize, Default, PartialEq)]
pub struct BoardMeta {
    /// `<name>@<state>` (cache layout) or the file stem (flat directory)
    pub id: String,
    pub name: String,
    /// model JSON
    pub path: String,
    /// the KiCad board of this state (real / project), for truth scoring
    #[serde(default)]
    pub kicad_pcb: Option<String>,
    #[serde(default)]
    pub split: Option<String>,
    /// real | synth | dir, or a project kind: the name of its cache directory (`rex`); `--kinds project` selects
    /// every project kind
    pub kind: String,
    /// split family (real: manifest `split_family`; synthetic: generator family)
    #[serde(default)]
    pub family: Option<String>,
    /// ripped | half | ref (see the module doc); `dir` boards: none
    #[serde(default)]
    pub state: Option<String>,
    /// model JSON of the reference routing of this board
    #[serde(default)]
    pub reference: Option<String>,
}

/// What to take from a corpus.
#[derive(Clone, Debug, Default)]
pub struct Select {
    /// train | validation | heldout (cache layout; default train)
    pub split: Option<String>,
    /// ripped | half | ref | all (cache layout; default ripped)
    pub state: Option<String>,
    /// regex on board ids
    pub boards: Option<String>,
    /// real,project,synth or a project kind's directory name (comma separated; default all)
    pub kinds: Option<String>,
}

/// Corpus kinds with their own layout; every other directory under a split is a project kind (`as-is` boards).
const PLAIN_KINDS: [&str; 2] = ["real", "synth"];

/// A board kind from a project directory (not real / synthetic / a flat directory).
pub fn is_project_kind(kind: &str) -> bool {
    !PLAIN_KINDS.contains(&kind) && kind != "dir"
}

pub fn is_cache(dir: &Path) -> bool {
    dir.join("index.json").exists() || ["train", "validation", "heldout"].iter().any(|s| dir.join(s).is_dir())
}

fn sorted_dirs(p: &Path) -> Vec<PathBuf> {
    let mut v: Vec<PathBuf> = std::fs::read_dir(p).map(|r| r.flatten().map(|e| e.path()).filter(|p| p.is_dir()).collect()).unwrap_or_default();
    v.sort();
    v
}

fn s(p: &Path) -> String {
    p.to_string_lossy().to_string()
}

/// Boards of `dir` (see the module doc), filtered by `sel`, sorted by id.
pub fn scan(dir: &Path, sel: &Select) -> anyhow::Result<Vec<BoardMeta>> {
    // absolute paths in the metadata: records stay usable from any working directory
    let abs = if dir.is_absolute() { dir.to_path_buf() } else { std::env::current_dir()?.join(dir) };
    let dir = abs.as_path();
    let re = match &sel.boards {
        Some(r) => Some(regex::Regex::new(r)?),
        None => None,
    };
    let kinds: Option<Vec<String>> = sel.kinds.as_ref().map(|k| k.split(',').filter(|x| !x.is_empty()).map(|x| x.to_string()).collect());
    let mut out = vec![];
    if !is_cache(dir) {
        let mut paths: Vec<_> = std::fs::read_dir(dir)?.flatten().map(|e| e.path()).filter(|p| p.extension().map(|x| x == "json").unwrap_or(false)).collect();
        paths.sort();
        for p in paths {
            let name = p.file_stem().unwrap().to_string_lossy().to_string();
            out.push(BoardMeta { id: name.clone(), name, path: s(&p), kind: "dir".into(), ..Default::default() });
        }
    } else {
        let split = sel.split.clone().unwrap_or_else(|| "train".into());
        anyhow::ensure!(["train", "validation", "heldout"].contains(&split.as_str()), "--split {split}: train | validation | heldout");
        let index: serde_json::Value = std::fs::read(dir.join("index.json")).ok().and_then(|b| serde_json::from_slice(&b).ok()).unwrap_or(serde_json::Value::Null);
        let root = dir.join(&split);
        // real
        for b in sorted_dirs(&root.join("real")) {
            let name = b.file_name().unwrap().to_string_lossy().to_string();
            let fam = index[&name]["split_family"].as_str().map(|x| x.to_string());
            let refm = b.join("reference").join(format!("{name}.model.json"));
            for (st, label, class) in [("ripped", "ripped", "ripped"), ("half", "half", "half"), ("reference", "ref", "ref")] {
                let m = b.join(st).join(format!("{name}.model.json"));
                if !m.exists() {
                    continue;
                }
                let pcb = b.join(st).join(format!("{name}.kicad_pcb"));
                out.push(BoardMeta {
                    id: format!("{name}@{label}"),
                    name: name.clone(),
                    path: s(&m),
                    kicad_pcb: pcb.exists().then(|| s(&pcb)),
                    split: Some(split.clone()),
                    kind: "real".into(),
                    family: fam.clone(),
                    state: Some(class.into()),
                    reference: (class != "ref" && refm.exists()).then(|| s(&refm)),
                });
            }
        }
        // project boards: every other kind directory, each board as it is (`as-is`)
        for (kind, b) in sorted_dirs(&root)
            .into_iter()
            .filter_map(|k| {
                let kind = k.file_name()?.to_string_lossy().to_string();
                (!PLAIN_KINDS.contains(&kind.as_str())).then_some((kind, k))
            })
            .flat_map(|(kind, k)| sorted_dirs(&k).into_iter().map(move |b| (kind.clone(), b)))
        {
            let name = b.file_name().unwrap().to_string_lossy().to_string();
            let d = b.join("as-is");
            let Some(m) = std::fs::read_dir(&d).ok().and_then(|r| {
                let mut v: Vec<PathBuf> = r.flatten().map(|e| e.path()).filter(|p| p.to_string_lossy().ends_with(".model.json")).collect();
                v.sort();
                v.into_iter().next()
            }) else { continue };
            let pcb = PathBuf::from(m.to_string_lossy().replace(".model.json", ".kicad_pcb"));
            let fam = index[&name]["split_family"].as_str().map(|x| x.to_string());
            out.push(BoardMeta { id: format!("{name}@as-is"), name, path: s(&m), kicad_pcb: pcb.exists().then(|| s(&pcb)), split: Some(split.clone()), kind, family: fam, state: Some("half".into()), reference: None });
        }
        // synthetic
        for g in sorted_dirs(&root.join("synth")) {
            let mut files: Vec<PathBuf> = std::fs::read_dir(&g)?.flatten().map(|e| e.path()).filter(|p| {
                let n = p.to_string_lossy();
                n.ends_with(".json") && !n.ends_with(".meta.json") && !n.ends_with(".ref.json")
            }).collect();
            files.sort();
            for f in files {
                let name = f.file_stem().unwrap().to_string_lossy().to_string();
                let refm = g.join(format!("{name}.ref.json"));
                let meta: serde_json::Value = std::fs::read(g.join(format!("{name}.meta.json"))).ok().and_then(|b| serde_json::from_slice(&b).ok()).unwrap_or(serde_json::Value::Null);
                let fam = meta["family"].as_str().map(|x| x.to_string()).or_else(|| index[&format!("synth:{name}")]["family"].as_str().map(|x| x.to_string()));
                let class = if name.contains("-partial") || name.contains("-congested") { "half" } else { "ripped" };
                out.push(BoardMeta { id: format!("{name}@start"), name: name.clone(), path: s(&f), kicad_pcb: None, split: Some(split.clone()), kind: "synth".into(), family: fam.clone(), state: Some(class.into()), reference: refm.exists().then(|| s(&refm)) });
                if refm.exists() {
                    out.push(BoardMeta { id: format!("{name}@ref"), name, path: s(&refm), kicad_pcb: None, split: Some(split.clone()), kind: "synth".into(), family: fam, state: Some("ref".into()), reference: None });
                }
            }
        }
        let st = sel.state.clone().unwrap_or_else(|| "ripped".into());
        anyhow::ensure!(["ripped", "half", "ref", "all"].contains(&st.as_str()), "--state {st}: ripped | half | ref | all");
        if st != "all" {
            out.retain(|b| b.state.as_deref() == Some(st.as_str()));
        }
    }
    if let Some(k) = &kinds {
        out.retain(|b| k.iter().any(|x| *x == b.kind || (x == "project" && is_project_kind(&b.kind))));
    }
    if let Some(r) = &re {
        out.retain(|b| r.is_match(&b.id));
    }
    out.sort_by(|a, b| a.id.cmp(&b.id));
    Ok(out)
}

/// Size class of a board by its pad count: `S` < 300, `M` < 1000, `L` < 3000, else `XL`.
pub fn size_class(pads: usize) -> &'static str {
    match pads {
        0..=299 => "S",
        300..=999 => "M",
        1000..=2999 => "L",
        _ => "XL",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scans_a_cache_layout() {
        let d = std::env::temp_dir().join(format!("zoo-corpus-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        let m = serde_json::to_vec(&crate::zoo::fixtures::two_nets()).unwrap();
        for st in ["ripped", "half", "reference"] {
            std::fs::create_dir_all(d.join("train/real/brd").join(st)).unwrap();
            std::fs::write(d.join("train/real/brd").join(st).join("brd.model.json"), &m).unwrap();
        }
        std::fs::create_dir_all(d.join("train/synth/g1")).unwrap();
        for f in ["g1-s1.json", "g1-s1.ref.json", "g1-s1-partial.json"] {
            std::fs::write(d.join("train/synth/g1").join(f), &m).unwrap();
        }
        std::fs::write(d.join("train/synth/g1/g1-s1.meta.json"), br#"{"family": "bga"}"#).unwrap();
        std::fs::write(d.join("index.json"), br#"{"brd": {"split_family": "fam"}}"#).unwrap();
        let ids = |sel: &Select| scan(&d, sel).unwrap().into_iter().map(|b| b.id).collect::<Vec<_>>();
        assert_eq!(ids(&Select::default()), vec!["brd@ripped", "g1-s1@start"]);
        assert_eq!(ids(&Select { state: Some("half".into()), ..Default::default() }), vec!["brd@half", "g1-s1-partial@start"]);
        assert_eq!(ids(&Select { state: Some("ref".into()), ..Default::default() }), vec!["brd@ref", "g1-s1@ref"]);
        let all = scan(&d, &Select { state: Some("all".into()), kinds: Some("real".into()), ..Default::default() }).unwrap();
        assert_eq!(all.len(), 3);
        assert_eq!(all[0].family.as_deref(), Some("fam"));
        assert!(all.iter().find(|b| b.id == "brd@ripped").unwrap().reference.is_some());
        assert!(scan(&d, &Select { split: Some("validation".into()), ..Default::default() }).unwrap().is_empty());
        assert_eq!(ids(&Select { boards: Some("^g1".into()), ..Default::default() }), vec!["g1-s1@start"]);
        let _ = std::fs::remove_dir_all(&d);
    }
}
