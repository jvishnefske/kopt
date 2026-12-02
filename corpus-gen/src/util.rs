//! small helpers
use sha2::{Digest, Sha256};

pub fn hash64(s: &str) -> u64 {
    let d = Sha256::digest(s.as_bytes());
    u64::from_le_bytes(d[..8].try_into().unwrap())
}

pub fn sha256_hex(b: &[u8]) -> String {
    let d = Sha256::digest(b);
    d.iter().map(|x| format!("{x:02x}")).collect()
}

/// format a parameter value the way it appears in board names (0.8 -> "0p8")
pub fn tag(v: f64) -> String {
    let s = format!("{v}");
    s.replace('.', "p")
}
