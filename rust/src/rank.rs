//! Lexicographic metric ranking (port of kopt/rank.py).
use std::collections::BTreeMap;

pub const DEFAULT: &str = "unrouted,via_violations,drc,vias,skew,bends,length,area";
pub type Metrics = BTreeMap<String, f64>;

pub fn parse(spec: Option<&str>) -> Vec<(String, f64)> {
    spec.unwrap_or(DEFAULT)
        .split(',')
        .map(|t| t.trim())
        .filter(|t| !t.is_empty())
        .map(|t| match t.strip_prefix('-') {
            Some(n) => (n.to_string(), -1.0),
            None => (t.to_string(), 1.0),
        })
        .collect()
}

fn val(m: &Metrics, n: &str) -> f64 {
    m.get(n).copied().unwrap_or(0.0)
}

pub fn key(m: &Metrics, order: &[(String, f64)]) -> Vec<f64> {
    order.iter().map(|(n, s)| ((s * val(m, n)) * 1e9).round() / 1e9).collect()
}

pub fn cmp_keys(a: &[f64], b: &[f64]) -> std::cmp::Ordering {
    for (x, y) in a.iter().zip(b) {
        match x.partial_cmp(y).unwrap_or(std::cmp::Ordering::Equal) {
            std::cmp::Ordering::Equal => continue,
            o => return o,
        }
    }
    std::cmp::Ordering::Equal
}

pub fn better(a: &Metrics, b: &Metrics, order: &[(String, f64)]) -> bool {
    cmp_keys(&key(a, order), &key(b, order)) == std::cmp::Ordering::Less
}

pub fn worse_on(new: &Metrics, old: &Metrics, names: &[String]) -> Vec<String> {
    let mut bad = vec![];
    for (n, s) in parse(Some(&names.join(","))) {
        if s * val(new, &n) > s * val(old, &n) + 1e-9 {
            bad.push(n);
        }
    }
    bad
}

pub fn parse_target(spec: Option<&str>) -> BTreeMap<String, f64> {
    let mut out = BTreeMap::new();
    for t in spec.unwrap_or("").split(',') {
        if let Some((k, v)) = t.split_once('=') {
            if let Ok(x) = v.trim().parse() {
                out.insert(k.trim().to_string(), x);
            }
        }
    }
    out
}

pub fn target_met(m: &Metrics, t: &BTreeMap<String, f64>) -> bool {
    !t.is_empty() && t.iter().all(|(k, v)| val(m, k) <= v + 1e-9)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn m(v: &[(&str, f64)]) -> Metrics {
        v.iter().map(|(k, x)| (k.to_string(), *x)).collect()
    }
    #[test]
    fn order_and_targets() {
        let a = m(&[("unrouted", 0.), ("drc", 2.), ("vias", 10.)]);
        let b = m(&[("unrouted", 0.), ("drc", 1.), ("vias", 50.)]);
        let d = parse(None);
        assert!(better(&b, &a, &d));
        assert!(better(&a, &b, &parse(Some("vias,drc"))));
        assert_eq!(key(&m(&[("parallel", 0.5)]), &parse(Some("-parallel"))), vec![-0.5]);
        assert_eq!(worse_on(&m(&[("drc", 3.)]), &m(&[("drc", 1.)]), &["drc".into()]), vec!["drc".to_string()]);
        assert!(target_met(&m(&[("unrouted", 0.), ("drc", 0.)]), &parse_target(Some("unrouted=0,drc=0"))));
    }
}
