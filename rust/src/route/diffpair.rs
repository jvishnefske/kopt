//! Differential-pair detection by net name only (port of kopt/route/diffpairs.py `detect`).
//!
//! Suffix rules, in priority order: `X_P`/`X_N`, `X+`/`X-`, and bare `XP`/`XN` (bare only when the shared
//! stem is at least 2 characters, so `ABP`/`ABN` pairs but `AP`/`AN` does not). Both nets must exist.
//! No part numbers or pad geometry are used.

use std::collections::BTreeSet;

/// (p_net, n_net) pairs found among `nets`, in first-match order.
pub fn detect(nets: &[String]) -> Vec<(String, String)> {
    let names: BTreeSet<&str> = nets.iter().map(|s| s.as_str()).collect();
    // (positive suffix, negative suffix) in priority order
    const RULES: [(&str, &str); 3] = [("_P", "_N"), ("+", "-"), ("P", "N")];
    let mut out: Vec<(String, String)> = vec![];
    let mut used: BTreeSet<&str> = BTreeSet::new();
    for (pos, neg) in RULES {
        for n in &names {
            if used.contains(n) {
                continue;
            }
            let Some(base) = n.strip_suffix(pos) else { continue };
            if base.is_empty() {
                continue;
            }
            if pos == "P" && base.chars().count() < 2 {
                continue;
            }
            let other = format!("{base}{neg}");
            if let Some(o) = names.get(other.as_str()) {
                if !used.contains(o) {
                    out.push((n.to_string(), o.to_string()));
                    used.insert(n);
                    used.insert(o);
                }
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    fn v(xs: &[&str]) -> Vec<String> {
        xs.iter().map(|s| s.to_string()).collect()
    }
    #[test]
    fn positives() {
        assert_eq!(detect(&v(&["X_P", "X_N"])), vec![("X_P".to_string(), "X_N".to_string())]);
        assert_eq!(detect(&v(&["X+", "X-"])), vec![("X+".to_string(), "X-".to_string())]);
        assert_eq!(detect(&v(&["ABP", "ABN"])), vec![("ABP".to_string(), "ABN".to_string())]);
    }
    #[test]
    fn negatives() {
        // ABQ is not a negative partner of ABP
        assert!(detect(&v(&["ABP", "ABQ"])).is_empty());
        // unpaired positive
        assert!(detect(&v(&["X_P"])).is_empty());
        // bare P/N needs a stem of >= 2 characters: DP/DN (stem "D") is not paired by name
        assert!(detect(&v(&["DP", "DN"])).is_empty());
        assert!(detect(&v(&["AP", "AN"])).is_empty());
    }
}
