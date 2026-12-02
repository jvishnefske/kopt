# `kopt check` / `kopt gate`: the check interface

Every check is a named entry of one registry (`check::registry()` in `mod.rs`) and returns one
`CheckResult`. `kopt check BOARD NAME...` runs the named checks (or `all` = the checks with `in_all() == true`:
`drc`, `parity`, `unrouted`); `kopt gate BOARD --base BASE` runs `[gate] checks` against a base board.

```rust
pub trait Check: Sync {
    fn name(&self) -> &'static str;          // CLI name, also the key of `[check.<name>]` in kopt.toml
    fn about(&self) -> &'static str;         // one line for `kopt check --list`
    fn in_all(&self) -> bool { false }       // part of `kopt check BOARD all`
    fn run(&self, ctx: &Ctx) -> CheckResult;
}

pub struct CheckResult {
    pub name: String,
    pub status: Status,      // pass | fail | skip | error | not_implemented
    pub summary: String,     // one line for humans
    pub metrics: Value,      // small numbers (the plugin and tables read these)
    pub details: Value,      // anything else (lists, per-net data); omitted when null
}
```

`Ctx` gives a check:

| field / method | what |
|---|---|
| `ctx.board`, `ctx.base` | staged copies (board + `.kicad_pro` + `.kicad_dru` + schematic files) in a work dir; KiCad may write next to them, the user's files are never touched |
| `ctx.cfg` | the whole `kopt.toml` (`Config`); put your options under `[check.<name>]` (typed struct in `config.rs::CheckCfg`, today a free-form table for `length` / `power` / `bom`) |
| `ctx.kicad` | the KiCad bridge: `cli()`, `helper()` (pcbnew ops), `drc()`, `refill()`, `export_pos()` |
| `ctx.drc(Which)` | memoised kicad-cli DRC report (zones refilled, parity when a schematic is present) |
| `ctx.unrouted(Which)` | memoised unrouted count (`[check.unrouted] source`: pcbnew connectivity or DRC unconnected items) |
| `ctx.info(Which)` | memoised pcbnew board facts (vias by kind / size, footprints with position / side / rotation, track widths, length) |
| `ctx.pos()` | the position file rows of the board |
| `ctx.limits` | command-line limits (`--max-unrouted`, gate mode) |
| `ctx.work` | a scratch directory for your own files |

Exit codes of a run (`Outcome::exit_code`): 0 every check passed or was skipped, 1 a check failed, 2 a check errored
or is `not_implemented`. `--json` prints `{"board", "base", "pass", "checks": [CheckResult...]}`.

## Adding a check (Phase 3 `length`, Phase 4 `power`, `bom`)

1. Implement `Check` in a module of your phase (e.g. `src/tune/check.rs`), using `ctx.info` / `ctx.kicad.helper()`
   or a new helper op if you need more pcbnew data (add the op to `rust/kicad-helper/kopt_kicad.py` and a method to
   `kicad::helper::Helper`).
2. Replace the `Stub { name: "length", .. }` line in `registry()` with your check (one line). The name stays, so
   `kopt check BOARD length` and the plugin keep working.
3. Give the options a typed struct in `config.rs` (`CheckCfg::length` is a free-form `Table` today; keep
   `deny_unknown_fields` on the new struct) and add it to `kopt init`'s starter file if useful.
4. Tests: a unit test with a fake `Ctx` input where possible (see `mod.rs` tests), and an `#[ignore]` E2E in
   `rust/tests/e2e_kicad.rs` for the KiCad path.
