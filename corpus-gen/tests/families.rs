//! Generator invariants: determinism per seed, serde round trip of the model, legal pads (no overlap, every
//! clearance), nets with >= 2 pads, certified references are complete and legal, and the suite is
//! byte-for-byte reproducible.

use corpus_gen::board::model_json;
use corpus_gen::check;
use corpus_gen::families::{Params, FAMILIES};
use corpus_gen::suite::{self, SUITE};
use kopt::model::Model;

fn small(family: &str) -> Params {
    match family {
        "bga" => Params::from(&[("n", "8"), ("pitch", "0.8"), ("layers", "4"), ("depop", "random")]),
        "ring" => Params::from(&[("per_side", "6"), ("layers", "2")]),
        "bus" => Params::from(&[("n", "6")]),
        "rent" => Params::from(&[("parts", "12")]),
        "lattice" => Params::from(&[("w", "12"), ("h", "10"), ("nets", "10")]),
        "conn" => Params::from(&[("pins", "6"), ("pairs", "1")]),
        "power" => Params::from(&[("ics", "2")]),
        _ => Params::default(),
    }
}

fn json_of(family: &str, p: &Params, seed: u64, variant: &str) -> (String, Option<String>) {
    let mut g = suite::build(family, p, seed, variant).unwrap();
    g.start.name = "t".into();
    let s = serde_json::to_string(&model_json(&g.start.model(), &g.start)).unwrap();
    let r = g.reference.as_mut().map(|r| {
        r.name = "t".into();
        serde_json::to_string(&model_json(&r.model(), r)).unwrap()
    });
    (s, r)
}

#[test]
fn deterministic_per_seed_and_seeds_differ() {
    for f in FAMILIES {
        let p = small(f);
        let a = json_of(f, &p, 3, "plain");
        let b = json_of(f, &p, 3, "plain");
        assert_eq!(a, b, "{f}: same seed, different output");
        if *f != "conn" {
            // conn field boards without scramble are fully determined by their parameters
            let c = json_of(f, &p, 4, "plain");
            assert_ne!(a.0, c.0, "{f}: seeds 3 and 4 gave the same board");
        }
    }
}

#[test]
fn model_round_trips_through_serde() {
    for f in FAMILIES {
        let mut g = suite::build(f, &small(f), 1, "plain").unwrap();
        for b in [Some(&mut g.start), g.reference.as_mut()].into_iter().flatten() {
            let m = b.model();
            let v = model_json(&m, b);
            let back: Model = serde_json::from_value(v.clone()).unwrap();
            assert_eq!(serde_json::to_value(&back).unwrap(), serde_json::to_value(&m).unwrap(), "{f}");
            // the extract-only keys survive in the JSON
            let p0 = &v["footprints"][0]["pads"][0];
            assert!(p0.get("shape").is_some() && v.get("dru_text").is_some() && v["netclasses"]["Default"].get("uvia_d").is_some());
        }
    }
}

#[test]
fn every_suite_board_is_legal_and_well_formed() {
    for e in SUITE {
        let p = Params::from(e.params);
        for &seed in e.seeds {
            let mut vs = vec!["plain"];
            vs.extend(e.variants.iter().copied());
            for v in vs {
                let Ok(g) = suite::build(e.family, &p, seed, v) else { continue };
                let name = format!("{}-{} s{seed} {v}", e.family, e.label);
                let m = g.start.model();
                // pads (and any pre-routed copper) keep every clearance
                let r = check::check(&m);
                assert_eq!(r.n_violations, 0, "{name}: start state violations {:?}", r.violations);
                // every net has >= 2 pads
                for (n, c) in m.pad_counts() {
                    assert!(c >= 2, "{name}: net {n} has {c} pad(s)");
                }
                for n in m.nets.keys() {
                    assert!(m.pad_counts().get(n).copied().unwrap_or(0) >= 2, "{name}: net {n} without pads");
                }
                // a certified reference is complete and legal
                if let Some(rb) = &g.reference {
                    let rr = check::check(&rb.model());
                    assert_eq!((rr.n_violations, rr.unrouted_total), (0, 0), "{name}: reference {:?}", rr.violations);
                    assert_eq!(g.start.meta.feasible, "known");
                }
            }
        }
    }
}

#[test]
fn suite_is_byte_identical() {
    let base = std::env::temp_dir().join(format!("corpus-gen-test-{}", std::process::id()));
    let (a, b) = (base.join("a"), base.join("b"));
    suite::run_suite(&a).unwrap();
    suite::run_suite(&b).unwrap();
    let mut n = 0;
    for e in walk(&a) {
        let rel = e.strip_prefix(&a).unwrap();
        let other = b.join(rel);
        assert_eq!(std::fs::read(&e).unwrap(), std::fs::read(&other).unwrap(), "{}", rel.display());
        n += 1;
    }
    assert_eq!(n, walk(&b).len());
    assert!(n > 100);
    // no two boards with the same start state
    let mut seen = std::collections::BTreeMap::new();
    for e in walk(&a).into_iter().filter(|p| p.to_string_lossy().ends_with(".json") && !p.to_string_lossy().ends_with(".meta.json") && !p.to_string_lossy().ends_with(".ref.json")) {
        let mut v: serde_json::Value = serde_json::from_slice(&std::fs::read(&e).unwrap()).unwrap();
        if v.get("footprints").is_none() {
            continue;
        }
        v["board"] = serde_json::Value::Null;
        let k = serde_json::to_string(&v).unwrap();
        if let Some(prev) = seen.insert(k, e.clone()) {
            panic!("identical boards: {} and {}", prev.display(), e.display());
        }
    }
    std::fs::remove_dir_all(&base).ok();
}

fn walk(d: &std::path::Path) -> Vec<std::path::PathBuf> {
    let mut out = vec![];
    for e in std::fs::read_dir(d).unwrap() {
        let p = e.unwrap().path();
        if p.is_dir() {
            out.extend(walk(&p));
        } else {
            out.push(p);
        }
    }
    out.sort();
    out
}
