//! The shipped presets and the registry tiers (`zoo-research` feature, default off).
//!
//! A default build registers only what the presets need: the three preset entries, the entries they look up by name
//! (`Internal`), the reference algorithms and every composable stage. Everything else the zoo produced is registered
//! only with `--features zoo-research` (`smt` implies it); the battle harness builds with it.
//! Gating is on the registration calls only (`#[cfg(feature = "zoo-research")] r.algo(..)`): every module still
//! compiles, and stage seeds are name hashes, so no output depends on which entries are registered.
//!
//! The preset aliases `best`, `fast` and `classic` are registry entries themselves (`zoo run --algo best`), stages
//! with `algo: false` so that `battle --algos all` is unchanged. An alias runs its entry's stage on the same board and
//! context, so its output is that entry's, bit for bit (golden test below).
//!
//! **`best`'s size guard (TICKETS.md P1-T5).** `best` runs `pfan-tail-fx-r5p` on boards with at most
//! [`BEST_MAX_PADS`] pads and `select-by-features` above. Round 3 (maintainers' archive: round 3 report, frozen binaries,
//! budget 2e8, 180 s cap; pads = the record's `pads`, the sum of footprint pads, as here): on every train /
//! validation / held-out board up to 2 118 pads (largest: kicad-video 2 118, rex 2 087, mch2022-badge 1 548,
//! butterstick 1 639, jetson-nano 1 528) r5p is ahead of or level with select-by-features (mean over the 30 board-states
//! above 1 000 pads +0.012); on the held-out XL boards, the portfolio is cut by the wall cap and select-by-features
//! wins: kria-k26 2 728 pads −0.12 / −0.12 (ripped / half), agx-thor 4 862 −0.06 / −0.12, thunderscope 2 970 −0.004
//! (and 0.0 for both at @half: tile-solve timeout, P1-T4). No board lies between 2 118 and 2 728 pads; the cut is the
//! middle of that gap, rounded: 2 400. All train and validation boards are below it, so `best` is `pfan-tail-fx-r5p`
//! on every Round 3 train / validation key.

use std::sync::Arc;

use crate::zoo::registry::{registry, Entry, Registry};
use crate::zoo::{Board, Ctx, Kind, Stage};

/// What an entry is for (metadata only: no effect on ordering, seeds or hashes).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Tier {
    /// a preset's entry (`PRESETS`)
    Preset,
    /// a preset alias (`best`, `fast`, `classic`)
    Alias,
    /// a baseline / reference algorithm (`REFERENCES`)
    Reference,
    /// an algorithm a preset or reference looks up by name (`INTERNAL`)
    Internal,
    /// a composable building block (`Registry::stage`)
    Stage,
    /// everything else: registered only with the `zoo-research` feature
    Research,
}

/// (alias, entry): `zoo run --algo best` runs `pfan-tail-fx-r5p` (with `best`'s size guard, `BEST_MAX_PADS`).
pub const PRESETS: [(&str, &str); 3] = [("best", "pfan-tail-fx-r5p"), ("fast", "portfolio-merge-esc4-pfan-tail60"), ("classic", "pathfinder-v1")];

/// `best` above this many pads: `BEST_LARGE` (module doc: Round 3 benchmark).
pub const BEST_MAX_PADS: usize = 2400;
/// `best`'s entry on boards with more than `BEST_MAX_PADS` pads.
pub const BEST_LARGE: &str = "select-by-features";

/// Reference algorithms kept in the default build (battle baselines, contract and unit tests, `BEST_LARGE`).
pub const REFERENCES: [&str; 4] = ["noop", "incumbent-v2", "greedy-lee", "select-by-features"];

/// Algorithms the presets and references resolve by name (`portfolio::resolve`): pfan-tail-fx-r5p's base
/// (`pfan_tail_fx::BASE`), the pfan-tail members (`MERGE_ESC4` + `pfan-before`), and select-by-features' candidate
/// routers (`select_features::fitted`: pathfinder-v1, tile-solve, topo-rubberband, astar-ripup).
pub const INTERNAL: [&str; 5] = ["portfolio-merge-esc4-pfan-tail", "pfan-before", "tile-solve", "topo-rubberband", "astar-ripup"];

/// The tier of a registry entry, from its name (`algo`: registered with `Registry::algo`).
pub fn tier_of(name: &str, algo: bool) -> Tier {
    if PRESETS.iter().any(|p| p.1 == name) {
        Tier::Preset
    } else if PRESETS.iter().any(|p| p.0 == name) {
        Tier::Alias
    } else if REFERENCES.contains(&name) {
        Tier::Reference
    } else if INTERNAL.contains(&name) {
        Tier::Internal
    } else if !algo {
        Tier::Stage
    } else {
        Tier::Research
    }
}

/// The registry entry a preset alias (or an entry name) stands for.
pub fn preset(name: &str) -> anyhow::Result<&'static Entry> {
    let e = PRESETS.iter().find(|p| p.0 == name).map(|p| p.1).unwrap_or(name);
    registry().get(e).ok_or_else(|| anyhow::anyhow!("preset {name}: {e} not registered"))
}

/// A preset alias: runs `entry` (or `large.1` on boards with more than `large.0` pads) on the same board and context.
pub struct Alias {
    pub name: &'static str,
    pub entry: &'static str,
    pub large: Option<(usize, &'static str)>,
}

impl Alias {
    /// The entry this alias runs on `b`.
    pub fn pick(&self, b: &Board) -> &'static str {
        match self.large {
            Some((max, big)) if pads(b) > max => big,
            _ => self.entry,
        }
    }
}

/// Pads of the board (as the arena records it: `RunRecord::pads`).
pub fn pads(b: &Board) -> usize {
    b.model().footprints.iter().map(|f| f.pads.len()).sum()
}

impl Stage for Alias {
    fn name(&self) -> &str {
        self.name
    }
    fn kind(&self) -> Kind {
        Kind::Route
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let e = self.pick(b);
        let st: Arc<dyn Stage> = registry().get(e).ok_or_else(|| anyhow::anyhow!("preset {}: {e} not registered", self.name))?.stage.clone();
        ctx.event(self.name, "preset", serde_json::json!({"entry": e, "pads": pads(b)}));
        st.run(b, ctx)
    }
}

/// Registers the preset aliases (called by `registry()` after the generated `register_all`).
pub fn register(r: &mut Registry) {
    for (alias, entry) in PRESETS {
        let large = (alias == "best").then_some((BEST_MAX_PADS, BEST_LARGE));
        let about = match large {
            Some((n, big)) => format!("preset: {entry} (above {n} pads: {big})"),
            None => format!("preset: {entry}"),
        };
        r.stage(Alias { name: alias, entry, large }, &about);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::algos::portfolio::{resolve, MERGE_ESC4};
    use crate::zoo::{arena, fixtures, Budget};

    #[test]
    fn presets_resolve() {
        for (alias, entry) in PRESETS {
            let e = preset(alias).unwrap();
            assert_eq!(e.name, entry);
            assert_eq!(e.tier(), Tier::Preset, "{entry}");
            assert!(e.algo, "{entry}");
            let a = registry().get(alias).unwrap();
            assert_eq!(a.tier(), Tier::Alias);
            assert!(!a.algo, "{alias}: an alias must not change `battle --algos all`");
        }
        assert_eq!(registry().get(BEST_LARGE).unwrap().tier(), Tier::Reference);
    }

    #[test]
    fn preset_members_resolve() {
        for s in MERGE_ESC4.iter().copied().chain(["pfan-before", crate::zoo::algos::pfan_tail_fx::BASE]) {
            assert!(resolve(s).is_ok(), "{s}");
        }
        for n in REFERENCES.iter().chain(INTERNAL.iter()) {
            assert!(registry().get(n).map(|e| e.algo).unwrap_or(false), "{n}");
        }
        let noop = [registry().get("noop").unwrap()];
        for t in [arena::STD_WRAP, arena::STD2_WRAP] {
            assert_eq!(arena::wrap_entries(&noop, t).unwrap().len(), 1, "{t}");
        }
    }

    /// The default registry is exactly the presets' closure: fails loudly when a research algorithm is registered
    /// without `#[cfg(feature = "zoo-research")]`.
    #[test]
    fn default_registry_is_exactly() {
        let algos: Vec<&str> = registry().algos().map(|e| e.name.as_str()).collect();
        if cfg!(feature = "zoo-research") {
            // the research build registers everything the zoo produced (Round 3 battle entries among them)
            for n in ["portfolio-merge-3", "portfolio-merge-5", "portfolio-merge-esc4", "race-4", "auto-1", "pfan-instead", "push-shove", "incumbent-v1", "tile-solve-m"] {
                assert_eq!(registry().get(n).map(|e| e.tier()), Some(Tier::Research), "{n}");
            }
        } else {
            let mut want: Vec<&str> = PRESETS.iter().map(|p| p.1).chain(REFERENCES).chain(INTERNAL).collect();
            want.sort();
            assert_eq!(algos, want);
            assert!(registry().all().all(|e| e.tier() != Tier::Research), "research entry in the default build");
        }
        for (alias, _) in PRESETS {
            assert!(registry().get(alias).is_some(), "{alias}");
        }
    }

    fn run(name: &str, m: crate::model::Model) -> String {
        let ctx = Ctx::new(crate::config::Config::default(), 0, Budget::new(20_000_000, None));
        registry().get(name).unwrap().stage.run(&Board::new(m), &ctx).unwrap().hex()
    }

    /// Output hashes on the fixtures (budget 2e7, seed 0), recorded from the `zoo-final` (4c6b865) binary before the
    /// registry trim; the same in the default and the `zoo-research` build. Each alias gives its entry's hash.
    #[test]
    fn presets_hash_golden() {
        const G: [(&str, [&str; 6]); 5] = [
            ("pfan-tail-fx-r5p", ["de3e36d8e7730366262074e8815c18e4685efc56963d2d20bebaeb4fdb8d3d75", "48569f10ae5a1ea0df660c1156e2b2451f33e56799bee19f7b8263aa2aee3f51", "f9fd452671ae14a67725dff407cbb607d207dc89dba58b1f65cc9f7b738e8b5f", "a7c3f92b5292c8218cbc36a2061f67600cd877b004c1c65b4ca6f55b657dadac", "e9b491da4978010485fab002bbae9dc9851a735a1bf8f6c7f887abb05bb4d478", "ae68a82fa12faeaeab4445aa0c8b7ed35b63f34a8facf4eca197a5b8bb9e2d44"]),
            ("portfolio-merge-esc4-pfan-tail60", ["de3e36d8e7730366262074e8815c18e4685efc56963d2d20bebaeb4fdb8d3d75", "48569f10ae5a1ea0df660c1156e2b2451f33e56799bee19f7b8263aa2aee3f51", "f9fd452671ae14a67725dff407cbb607d207dc89dba58b1f65cc9f7b738e8b5f", "a7c3f92b5292c8218cbc36a2061f67600cd877b004c1c65b4ca6f55b657dadac", "e9b491da4978010485fab002bbae9dc9851a735a1bf8f6c7f887abb05bb4d478", "ae68a82fa12faeaeab4445aa0c8b7ed35b63f34a8facf4eca197a5b8bb9e2d44"]),
            ("pathfinder-v1", ["bb7f461ecf38f6c05094391e744bacfe2bc4762e1f0a871af57d6b54631896b7", "3f184b30783695bf223dd3c5f53d7001fdea878f8cc65f720b55e3e14d85c408", "bfdbe6fb56f6f34f0f54e7abbd5a645a9241e6b72b9b1b3b4a776abfd37d142b", "a7c3f92b5292c8218cbc36a2061f67600cd877b004c1c65b4ca6f55b657dadac", "e9b491da4978010485fab002bbae9dc9851a735a1bf8f6c7f887abb05bb4d478", "ae68a82fa12faeaeab4445aa0c8b7ed35b63f34a8facf4eca197a5b8bb9e2d44"]),
            ("incumbent-v2", ["00b04928be59bd94dbd3dc8d4eb1d3c1dfecf868dd4305601a24cb3007dab4a8", "3f184b30783695bf223dd3c5f53d7001fdea878f8cc65f720b55e3e14d85c408", "bfdbe6fb56f6f34f0f54e7abbd5a645a9241e6b72b9b1b3b4a776abfd37d142b", "a7c3f92b5292c8218cbc36a2061f67600cd877b004c1c65b4ca6f55b657dadac", "e9b491da4978010485fab002bbae9dc9851a735a1bf8f6c7f887abb05bb4d478", "ae68a82fa12faeaeab4445aa0c8b7ed35b63f34a8facf4eca197a5b8bb9e2d44"]),
            ("select-by-features", ["00b04928be59bd94dbd3dc8d4eb1d3c1dfecf868dd4305601a24cb3007dab4a8", "741e8b4eb2987bfe31251b22ab8a955446c3478713d4e546dcc548f4f0edfcfa", "b552d04d5211765185eb63b58d31eaad3494fdefed436f1ac41e99f2ffe555ae", "a7c3f92b5292c8218cbc36a2061f67600cd877b004c1c65b4ca6f55b657dadac", "e9b491da4978010485fab002bbae9dc9851a735a1bf8f6c7f887abb05bb4d478", "ae68a82fa12faeaeab4445aa0c8b7ed35b63f34a8facf4eca197a5b8bb9e2d44"]),
        ];
        let fx = fixtures::all();
        assert_eq!(fx.iter().map(|f| f.0).collect::<Vec<_>>(), ["ball_field", "crossing", "dense", "empty_netlist", "routed", "two_nets"]);
        let golden = |e: &str| G.iter().find(|g| g.0 == e).unwrap().1;
        for (e, hs) in G {
            for ((n, m), h) in fx.iter().zip(hs) {
                assert_eq!(run(e, m.clone()), h, "{e} on {n}");
            }
        }
        // the aliases: the fixtures are far below BEST_MAX_PADS, so best = pfan-tail-fx-r5p
        for (alias, entry) in PRESETS {
            for ((n, m), h) in fx.iter().zip(golden(entry)) {
                assert!(pads(&Board::new(m.clone())) <= BEST_MAX_PADS);
                assert_eq!(run(alias, m.clone()), h, "{alias} on {n}");
            }
        }
        // the size guard: above the threshold `best` is select-by-features (threshold lowered to 0 for the fixtures)
        let guarded = Alias { name: "best", entry: "pfan-tail-fx-r5p", large: Some((0, BEST_LARGE)) };
        for ((n, m), h) in fx.iter().zip(golden(BEST_LARGE)) {
            let b = Board::new(m.clone());
            let ctx = Ctx::new(crate::config::Config::default(), 0, Budget::new(20_000_000, None));
            let want = if pads(&b) > 0 { h.to_string() } else { golden("pfan-tail-fx-r5p")[fx.iter().position(|f| f.0 == *n).unwrap()].to_string() };
            assert_eq!(guarded.run(&b, &ctx).unwrap().hex(), want, "guarded best on {n}");
        }
    }

    #[test]
    fn best_size_guard_picks_by_pads() {
        let a = Alias { name: "best", entry: "pfan-tail-fx-r5p", large: Some((BEST_MAX_PADS, BEST_LARGE)) };
        let small = Board::new(fixtures::ball_field());
        assert_eq!(a.pick(&small), "pfan-tail-fx-r5p");
        let low = Alias { large: Some((pads(&small) - 1, BEST_LARGE)), ..a };
        assert_eq!(low.pick(&small), BEST_LARGE);
        let eq = Alias { large: Some((pads(&small), BEST_LARGE)), ..low };
        assert_eq!(eq.pick(&small), "pfan-tail-fx-r5p", "the threshold itself is still small");
    }
}
