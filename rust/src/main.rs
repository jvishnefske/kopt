//! `kopt-rs`: the legacy binary name, kept for one release (external scripts and `zoo battle` harnesses call
//! `rust/target/release/kopt-rs ...`). Same command tree as `kopt legacy ...` plus `kopt-rs zoo ...`.
fn main() {
    std::process::exit(kopt::cli::legacy::kopt_rs_main());
}
