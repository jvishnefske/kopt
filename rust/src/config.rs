//! `kopt.toml`: the one configuration file of kopt (everything board-specific lives here or on the CLI).
//!
//! The Rust schema below is the single source of truth: `kopt config --schema` prints it as JSON Schema,
//! `kopt config check` validates a file against it, `kopt init` writes a starter file. Every section is optional and
//! every table rejects unknown keys (`deny_unknown_fields`): a typo is an error, not a silently ignored setting.
//!
//! # Sections
//!
//! | section | consumer |
//! |---|---|
//! | `[rules]`, `[[rules.region]]` | rules / the router zoo (neck-down regions, derived regions, DRU clearance mode) |
//! | `[rank]` | legacy router ranking order |
//! | `[score]` | the zoo's fast scorer (zone fill mode) |
//! | `[fine_escape]` (+ `.reduce_vias`) | the `fine-escape*` stages (P1d) |
//! | `[route]` | `kopt route` defaults (preset, budget, wall time, seed, nets, never-worse) |
//! | `[gate]` | `kopt gate` / `kopt check` thresholds (max unrouted, bottom side, moves, through vias, DRC types) |
//! | `[check.<name>]` | per-check options (`drc`, `parity`, `unrouted`, `length`; placeholders `power`, `bom`) |
//! | `[kicad]` | KiCad tool locations (`cli`, `python`, `pythonpath`) |
//! | `[length]`, `[[length.group]]` | `kopt check length` / `kopt tune` rule groups (rule packs: `rules/*.toml`) |
//! | `[tune]` | `kopt tune` (accordion / trombone tuner options) |
//! | `[stackup]` | copper thickness per layer class (`preset = "jlc-6l"` = JLC06161H-3313: 1 oz outer, 0.5 oz inner); P4 |
//! | `[decap]` | constrained decoupling-capacitor placement (`kopt place --decap`: BGA escape pockets kept free) |
//! | `[[bus]]` | topology-aware bus routing (`kopt route --bus`: fly-by chains, point-to-point lanes, layers, stub limit) |
//! | `[power]`, `[power.rails.<name>]` | power rails (net, source pads, loads, current, ΔT): `kopt check power`, `kopt power ..` (P4) |
//! | `[check.power]`, `[check.bom]` | options of `kopt check power` / `kopt check bom` (P3b) |
//! | `[edge_footprints]`, `[edges]`, `[side]`, `[bus.<name>]`, `[length_groups.*]`, `[placement]` | Python-only consumers of the legacy `kopt` package (kept so existing files stay valid); free-form |
//!
//! # Resolved divergences from the former Python reader (`kopt/config.py`)
//!
//! `kopt/config.py` is deprecated; it still reads the same file for the Python-only keys. One semantics each:
//!
//! 1. `rules.dru_clearance`: same in both (`netclass` | `max`).
//! 2. `rules.region[]` name / nets / footprints / rect / layers / width / clearance / margin: same.
//! 3. `rules.region[]` via / vip / escape_layers / escape_rows: Rust schema (Python ignored them).
//! 4. `rules.derive_regions` / `derive_perimeter` / `derive_via`: Rust only.
//! 5. `score.fills`: Rust only.
//! 6. `rank.order`: same.
//! 7. `edge_footprints`, `edges.auto`: Python-only, schema-listed as free-form tables (port with P3).
//! 8. `side.rule` / `side.bottom_allow`: `[gate] bottom_allow` is the key; `side.bottom_allow` is read as its alias
//!    when `[gate] bottom_allow` is unset ([`Config::bottom_allow`]).
//! 9. `bus`, `length_groups`: free-form (Python consumers); `length_groups` is superseded by `[[length.group]]` (P3).
//!    `bus` as an array of tables (`[[bus]]`) is the Rust bus router's ([`BusCfg`]); as a table of tables
//!    (`[bus.<name>]`) it stays the Python package's free-form section.
//! 10. `placement`, `route`: `placement` stays free-form (Python); `[route]` is redefined ([`RouteCfg`]).
//! 11. regex semantics: every pattern is **anchored** (full match, `^(?:..)$`) against the full or the short net name
//!     (`net_match`); a pattern may be a string **or an array of strings** (OR-ed); `@file` loads one pattern per line
//!     (blank lines and `#` comments skipped), OR-ed.
//! 12. `@file` paths are relative to **the config file's directory** (Python: the CWD); absolute paths stay.
//! 13. discovery: `--config PATH` (must exist), else `<board dir>/kopt.toml` when it exists, else the defaults
//!     ([`discover`]). The engine trees (`kopt zoo`, `kopt legacy`) keep explicit-only loading.
//! 14. unknown keys: an error (`deny_unknown_fields`) instead of silently ignored (both readers ignored them).
//! 15. defaults merge: Rust `Default` impls per section (Python: dict deep merge); a missing key is its default.
use regex::Regex;
use schemars::JsonSchema;
use serde::{Deserialize, Deserializer, Serialize};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

/// A net / reference pattern: one regex, or an array of regexes (OR-ed). Stored as one regex string.
#[derive(JsonSchema)]
#[serde(untagged)]
#[allow(dead_code)]
enum PatternSchema {
    One(String),
    Many(Vec<String>),
}

#[derive(Deserialize)]
#[serde(untagged)]
enum PatternIn {
    One(String),
    Many(Vec<String>),
}

fn join_patterns(v: Vec<String>) -> String {
    if v.len() == 1 {
        return v.into_iter().next().unwrap_or_default();
    }
    v.into_iter().map(|p| format!("(?:{p})")).collect::<Vec<_>>().join("|")
}

/// serde `deserialize_with` for `Option<String>` pattern fields: accepts a string or an array of strings.
pub fn de_pattern<'de, D: Deserializer<'de>>(d: D) -> Result<Option<String>, D::Error> {
    Ok(Option::<PatternIn>::deserialize(d)?.map(|p| match p {
        PatternIn::One(s) => s,
        PatternIn::Many(v) => join_patterns(v),
    }))
}

#[derive(Clone, Debug, Default, Deserialize, Serialize, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct RegionCfg {
    pub name: String,
    /// nets of the region (pattern)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub nets: Option<String>,
    /// footprints (references) whose pads span the region (pattern)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub footprints: Option<String>,
    /// explicit rectangle [x0, y0, x1, y1] (mm) instead of `footprints`
    pub rect: Option<[f64; 4]>,
    pub layers: Vec<String>,
    pub width: Option<f64>,
    pub clearance: Option<f64>,
    pub margin: Option<f64>,
    /// via [diameter, drill] used inside the region (through via)
    pub via: Option<[f64; 2]>,
    /// via-in-pad allowed for pads inside the region (filled + capped vias)
    pub vip: bool,
    pub escape_layers: Vec<String>,
    pub escape_rows: Option<usize>,
}

#[derive(Clone, Debug, Deserialize, Serialize, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct RulesCfg {
    /// `netclass` (KiCad 10: net-class clearance wins over custom DRU clearance rules) | `max` (the stricter)
    pub dru_clearance: String,
    pub region: Vec<RegionCfg>,
    /// router zoo: derive neck-down regions from the board (`zoo::ir::regions`) when no `region` is configured
    pub derive_regions: bool,
    /// derived regions also for perimeter packages (QFN / QFP / SON / connectors), not only pad arrays
    pub derive_perimeter: bool,
    /// via of a derived array region: "minimum" (the board's smallest legal via; default, measured 2026-11-26) |
    /// "largest" (the largest that fits the pocket)
    pub derive_via: String,
    /// the exact clearance check of new copper uses a region's `clearance` for copper wholly inside that region
    /// (a BGA ball field whose `.kicad_dru` lowers the net-class clearance there); default off: net-class
    /// clearances everywhere, as before
    pub region_clearance: bool,
}
impl Default for RulesCfg {
    fn default() -> Self {
        RulesCfg { dru_clearance: "netclass".into(), region: vec![], derive_regions: true, derive_perimeter: true, derive_via: "minimum".into(), region_clearance: false }
    }
}

#[derive(Clone, Debug, Deserialize, Serialize, Default, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct RankCfg {
    pub order: Option<String>,
}

/// `[score]`: how the zoo's fast scorer treats zone fills (`zoo::score::fast`).
#[derive(Clone, Debug, Deserialize, Serialize, Default, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct ScoreCfg {
    /// `stale` (the stored fills as they are), `delta` (default: refill around changed copper) or `full`
    pub fills: crate::zoo::ir::refill::Mode,
}

/// Free-form table (Python-only consumers and the P3 / P4 placeholders).
pub type Table = BTreeMap<String, serde_json::Value>;

#[derive(Clone, Debug, Deserialize, Serialize, Default, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct Config {
    pub rules: RulesCfg,
    pub rank: RankCfg,
    pub score: ScoreCfg,
    pub fine_escape: FineEscapeCfg,
    pub route: RouteCfg,
    /// `[spread]`: pre-routing placement spreading (`kopt route --spread`)
    pub spread: SpreadCfg,
    /// placement optimisation (`kopt place`, `kopt route --place` / `--rubber-band-parts`)
    pub place: PlaceCfg,
    /// critical loops (connector protection, bypass capacitors, switching converters) for the placement cost
    pub loops: LoopsCfg,
    /// the board perimeter detector
    pub perimeter: PerimeterCfg,
    pub gate: GateCfg,
    pub check: CheckCfg,
    pub kicad: KicadCfg,
    /// `[length]` + `[[length.group]]`: length / skew rule groups (`kopt check length`, `kopt tune`); usually in a
    /// rule pack (`--rules FILE.toml`, `[check.length] rules`) that has only this section
    pub length: LengthCfg,
    /// `[tune]`: options of the accordion / trombone tuner (`kopt tune`)
    pub tune: TuneCfg,
    /// `[power]`: power rails (`[power.rails.<name>]`) and IPC-2221 defaults (P4)
    pub power: PowerCfg,
    /// `[stackup]`: copper thickness of outer / inner layers (power rules, ampacity)
    pub stackup: StackupCfg,
    // ---- Python-only keys of the legacy `kopt` package (free-form, kept valid) ----
    pub edge_footprints: Table,
    pub edges: Table,
    pub side: SideCfg,
    /// `[[bus]]` (Rust bus router, [`BusCfg`]) or the legacy free-form `[bus.<name>]` tables
    pub bus: BusSection,
    /// `[decap]`: constrained decoupling-capacitor placement (`kopt place --decap`, the `decap-place` stage)
    pub decap: Option<DecapCfg>,
    pub length_groups: BTreeMap<String, Table>,
    pub placement: Table,
    #[serde(skip)]
    pub path: Option<String>,
    #[serde(skip)]
    pub raw: Option<serde_json::Value>,
}

// ------------------------------------------------------------------------------------------------------- [[bus]]

/// `bus`: `[[bus]]` entries for `kopt route --bus`, or the legacy `[bus.<name>]` tables of the Python package.
#[derive(Clone, Debug, Serialize, JsonSchema, PartialEq)]
#[serde(untagged)]
pub enum BusSection {
    Buses(Vec<BusCfg>),
    Legacy(BTreeMap<String, Table>),
}

impl Default for BusSection {
    fn default() -> Self {
        BusSection::Legacy(BTreeMap::new())
    }
}

impl BusSection {
    /// The `[[bus]]` entries (none for the legacy form).
    pub fn buses(&self) -> &[BusCfg] {
        match self {
            BusSection::Buses(v) => v,
            BusSection::Legacy(_) => &[],
        }
    }
}

impl<'de> Deserialize<'de> for BusSection {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        // an array is the Rust schema (strict: unknown keys are errors with their own message); a table is legacy
        #[derive(Deserialize)]
        #[serde(untagged)]
        enum Raw {
            List(Vec<serde_json::Value>),
            Map(BTreeMap<String, Table>),
        }
        match Raw::deserialize(d)? {
            Raw::List(v) => v.into_iter().enumerate().map(|(i, x)| serde_json::from_value::<BusCfg>(x).map_err(|e| serde::de::Error::custom(format!("[[bus]] #{}: {e}", i + 1)))).collect::<Result<Vec<_>, _>>().map(BusSection::Buses),
            Raw::Map(m) => Ok(BusSection::Legacy(m)),
        }
    }
}

/// `[[bus]]`: one group of nets routed with a topology (`kopt route --bus`, the `bus-topology` stage).
///
/// * `topology = "fly-by"`: every net is a daisy chain through the pads of `chain` in that order (controller,
///   first memory, second memory, ...); pads on other footprints (terminations) come last. No branch longer than
///   `stub` leaves the chain.
/// * `topology = "point-to-point"`: two-pad nets (byte lanes: DQ / DM / DQS) routed pad to pad; `chain` (when
///   given) names the two ends.
///
/// The nets of all buses are routed together by the negotiated-congestion router, on `layers` when given.
#[derive(Clone, Debug, Deserialize, Serialize, PartialEq, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct BusCfg {
    pub name: String,
    /// nets of the bus (pattern)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub nets: Option<String>,
    /// `fly-by` | `point-to-point`
    pub topology: String,
    /// footprint references in chain order (fly-by: controller first)
    pub chain: Vec<String>,
    /// longest stub (branch off the chain) at a chain terminal, mm
    pub stub: f64,
    /// copper layers the bus may route on (default: every routing layer)
    pub layers: Option<Vec<String>>,
}

impl Default for BusCfg {
    fn default() -> Self {
        BusCfg { name: String::new(), nets: None, topology: "fly-by".into(), chain: vec![], stub: 1.0, layers: None }
    }
}

/// `[decap]`: the `decap-place` stage (`kopt place --decap`): named decoupling capacitors moved to the nearest
/// legal spot clear of a BGA's reserved escape pockets, with a short loop to their rail pads and their pads
/// connected again by stubs or plane vias (never a via in a pad). Lengths in mm.
#[derive(Clone, Debug, Deserialize, Serialize, Default, PartialEq, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct DecapCfg {
    /// the capacitors to place (pattern on the reference; required)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub parts: Option<String>,
    /// footprints whose rail pads the capacitors serve (pattern; required)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub ic: Option<String>,
    /// nets whose balls' dog-bone pockets are reserved for escape vias (pattern; none: nothing reserved)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub reserve: Option<String>,
    /// footprints with reserved pockets (pattern; default `ic`)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub reserve_refs: Option<String>,
    /// ground nets: the capacitor pad on one of them is not the rail pad (pattern; default `GND.*|VSS.*`)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub ground: Option<String>,
    /// keep-out radius around a reserved pocket point (default 0.30: via radius + clearance)
    pub pocket_r: Option<f64>,
    /// rail pad to the nearest `ic` pad of its net at most this (default 6.0)
    pub max_loop: Option<f64>,
    /// search radius around the current position (default 8.0)
    pub radius: Option<f64>,
    /// candidate grid step (default 0.25)
    pub step: Option<f64>,
    /// new via [diameter, drill] (default: the net's via at the spot, a `[[rules.region]]` via inside a region)
    pub via: Option<[f64; 2]>,
    /// longest stub from a pad to own-net copper or to its new via (default 1.5)
    pub stub_max: Option<f64>,
    /// a new via's hole stays this far outside every pad (default 0.10; no via in pad)
    pub vip_gap: Option<f64>,
    /// also try the other quarter turns (default true)
    pub rotate: Option<bool>,
    /// width of the new stubs (default: the net's width at the pad, `[[rules.region]]` included)
    pub stub_width: Option<f64>,
}

// ------------------------------------------------------------------------------------------- [fine_escape] (P1d)

/// `[fine_escape]`: options of the `fine-escape*` stages (`zoo::stages::fine_escape::FxParams::merged`). Every key
/// is optional; an empty section (the default) leaves the stages as registered. Net regexes are `rx` patterns
/// (anchored, `@file`) matched against the full or the short net name (`net_match`), so `DRAM_.*` matches
/// `/CPU-DDR3, DDR3 MEM/DRAM_A4` and `\+.*` every power net however deep its sheet path (lessons E48 / E68).
#[derive(Clone, Debug, Deserialize, Serialize, Default, PartialEq, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct FineEscapeCfg {
    /// only open nets matching this are routed
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub nets: Option<String>,
    /// nets never ripped
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub hard_nets: Option<String>,
    /// when set, only signal nets matching this may be ripped
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub soft_nets: Option<String>,
    /// protected pours: zones of these nets are keep-outs for tracks and (`protect_vias`, default true) vias (E86)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub protect_nets: Option<String>,
    pub protect_vias: Option<bool>,
    /// `outer-pours`: every outer-layer pour but the ground's is a track keep-out (rex zone_prot.py); `none`
    pub protect_auto: Option<String>,
    /// reduce-vias mode after the open targets (E42 / E67)
    pub reduce_vias: Option<ReduceViasCfg>,
}

/// `[fine_escape.reduce_vias]`
#[derive(Clone, Debug, Deserialize, Serialize, Default, PartialEq, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct ReduceViasCfg {
    /// target nets (default: every complete signal net)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub nets: Option<String>,
    /// via cost in via pitches (default 12)
    pub via_pitches: Option<f64>,
    /// accept an equal board via count when the target loses vias and every touched net ends <= this many
    pub equal_cap: Option<usize>,
    /// only nets with more vias than this (default 2)
    pub min_vias: Option<usize>,
}

// ------------------------------------------------------------------------------------- end [fine_escape] (P1d)

// ------------------------------------------------------------------------------------------- P2: product sections

/// `[route]`: defaults of `kopt route` (a CLI flag wins).
#[derive(Clone, Debug, Deserialize, Serialize, PartialEq, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct RouteCfg {
    /// `best` | `fast` | `classic`, or any registered zoo entry name
    pub preset: String,
    /// work units: `size` (by pads x copper layers), `auto` (by pads) or a number such as `2e8`
    pub budget: String,
    /// wall-clock deadline, seconds (none: the budget alone ends the run, so a seed is reproducible)
    pub wall: Option<f64>,
    pub seed: u64,
    /// only changes on these nets are written back (pattern); copper of other nets stays as it is
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub nets: Option<String>,
    /// never-worse guard: `soft` (default) | `strict` | `off`
    pub never_worse: String,
    /// spread movable footprints apart before routing (`spread-place` stage, options in `[spread]`; default off)
    pub spread: bool,
    /// rubber-band the routed tracks afterwards (`rubber-band` stage: taut any-angle string pulling of the new
    /// copper, clearances kept; default off)
    pub rubber_band: bool,
    /// optimise the placement before routing (`place-opt` stage: extra-space pre-optimisation, critical loops,
    /// options in `[place]` and `[loops]`; default off)
    pub place: bool,
    /// after routing, rubber-band the components too (`rubber-band-parts` stage: movable parts slide to shorten
    /// their new tracks and critical loops, the tracks follow; implies the track rubber band; default off)
    pub rubber_band_parts: bool,
    /// copper layers the router may put new tracks on (allowlist, e.g. `["F.Cu", "In2.Cu", "B.Cu"]`); every other
    /// copper layer takes no new signal routing (vias still pass through it). Default: the derived routing layers
    /// (`kopt inspect`: outer layers, inner `signal` layers, and inner `power` layers that already carry tracks)
    pub layers: Option<Vec<String>>,
    /// route the `[[bus]]` nets with their topology first (`bus-topology` stage: fly-by chains, point-to-point
    /// lanes), then the preset on the rest; default off
    pub bus: bool,
}
impl Default for RouteCfg {
    fn default() -> Self {
        RouteCfg { preset: "best".into(), budget: "size".into(), wall: None, seed: 0, nets: None, never_worse: "soft".into(), spread: false, rubber_band: false, place: false, rubber_band_parts: false, layers: None, bus: false }
    }
}

/// `[place]`: options of the placement optimisation (`kopt place`, `kopt route --place`: the `place-opt` stage;
/// `kopt route --rubber-band-parts`: the `rubber-band-parts` stage). Every key is optional.
#[derive(Clone, Debug, Deserialize, Serialize, Default, PartialEq, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct PlaceCfg {
    /// only footprints whose reference matches may move (pattern; default `[gate] movable`, else
    /// `(C|R|L|FB|D|TP)\d+`)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub movable: Option<String>,
    /// footprints that never move (pattern), on top of the locked, through-hole and already-routed ones
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub freeze: Option<String>,
    /// largest distance of a footprint from where it was, mm (default `[gate] max_move`)
    pub max_move: Option<f64>,
    /// trial step, mm; halved twice when nothing fits (default 0.5)
    pub step: Option<f64>,
    /// also try the three other 90 degree orientations (default false: `kopt gate`'s `moves` check wants the
    /// rotation kept)
    pub rotate: Option<bool>,
    /// extra space of the pre-optimisation: the board is virtually enlarged by this factor about its centre
    /// (parts keep their size, the gaps grow) while the parts sort themselves by connectivity and critical
    /// loops; then they are compacted back and legalised. 1 = no pre-optimisation (default 1.5)
    pub extra_space: Option<f64>,
    /// routing halo around a footprint, in track pitches times sqrt(pads), 1..8 (default 0.5)
    pub halo: Option<f64>,
    /// weight of half-perimeter wirelength (per mm) (default 0.25)
    pub wirelength_weight: Option<f64>,
    /// refinement passes over the movable footprints (default 24)
    pub rounds: Option<usize>,
    /// nets with more pads than this are left out of the wirelength (rails; default 16)
    pub max_net_pads: Option<usize>,
    /// let surface-mount edge connectors slide along their board edge (default false: they stay)
    pub edge_slide: Option<bool>,
    /// `rubber-band-parts`: largest slide of a part after routing, mm (default: the smaller of `max_move` and 1.0)
    pub band_max_move: Option<f64>,
    /// `rubber-band-parts`: also move parts whose pads carry tracks of the input board, and drag those tracks
    /// (default false: only copper this run made is touched)
    pub band_input_copper: Option<bool>,
}

/// `[loops]`: the critical-loop detection (`kopt check BOARD loops`, the placement cost). Every key is optional.
#[derive(Clone, Debug, Deserialize, Serialize, Default, PartialEq, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct LoopsCfg {
    /// detect connector protection, bypass capacitors and converter loops (default true); false leaves only the
    /// declared `[[loops.loop]]`
    pub detect: Option<bool>,
    /// cost weight per mm of a connector-protection distance (default 4)
    pub connector_weight: Option<f64>,
    /// cost weight per mm of a bypass-capacitor loop (default 3; later capacitors of a pin weigh less)
    pub bypass_weight: Option<f64>,
    /// cost weight per mm of a converter loop (default 6; secondary loops half of it)
    pub converter_weight: Option<f64>,
    /// weight of a closed loop's area (per mm^2) against its length (per mm) (default 0.25)
    pub area_weight: Option<f64>,
    /// ground nets (pattern; default GND, AGND, PGND, VSS, ...)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub ground: Option<String>,
    /// power nets by name (pattern; default +3V3, VCC, VDD_x, VBUS, P24V, ...); nets with a zone or a power pin
    /// count as well
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub power: Option<String>,
    /// connectors by reference (pattern; default `(J|P|CN|CON|USB|X|XS|XP|RJ|SD)\d+`)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub connectors: Option<String>,
    /// TVS / ESD parts by value or footprint name (pattern; default SMBJ, SMAJ, PESD, USBLC, SM712, TPD.., ...)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub tvs: Option<String>,
    /// parts the detection leaves out (pattern on the reference)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub ignore: Option<String>,
    /// capacitors of at least this value are bulk, not bypass, uF (default 10)
    pub bulk_min_uf: Option<f64>,
    /// a capacitor further than this from every free power pin is not a bypass capacitor, mm (default 25)
    pub bypass_reach: Option<f64>,
    /// the feedback divider keeps this distance from the switch node, mm (default 3)
    pub fb_keepaway: Option<f64>,
    /// connector nets with more pads than this are not searched for protection (rails; default 24)
    pub max_net_pads: Option<usize>,
    /// declared loops
    #[serde(rename = "loop")]
    pub loops: Vec<crate::placement::loops::UserLoop>,
}

/// `[perimeter]`: the board perimeter detector (`kopt check BOARD perimeter`, placement containment).
#[derive(Clone, Debug, Deserialize, Serialize, Default, PartialEq, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct PerimeterCfg {
    /// largest gap between two Edge.Cuts shape ends that still chains them, mm (default 0.05)
    pub gap: Option<f64>,
    /// a connector whose body is within this of the board edge is an edge connector, mm (default 0.5)
    pub edge_margin: Option<f64>,
    /// connectors by reference for the edge-connector detection (pattern; default as `[loops] connectors`);
    /// `[edge_footprints]` names edge parts by footprint
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub connectors: Option<String>,
}

/// `[spread]`: options of the pre-routing placement spreading (`spread-place`, `kopt route --spread`). Every key is
/// optional; unset keys take the stage's defaults (`zoo::stages::spread::SpreadParams`).
#[derive(Clone, Debug, Deserialize, Serialize, Default, PartialEq, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct SpreadCfg {
    /// only footprints whose reference matches may move (pattern; default: every eligible footprint)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub movable: Option<String>,
    /// footprints that never move (pattern), on top of the locked, through-hole and already-connected ones
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub freeze: Option<String>,
    /// largest distance of a footprint from where it was, mm (default 2.0)
    pub max_move: Option<f64>,
    /// largest trial step, mm; halved twice when nothing fits (default 0.5)
    pub step: Option<f64>,
    /// routing halo around a footprint, in track pitches (width + clearance) times sqrt(pads), 1..8 (default 1.0)
    pub halo: Option<f64>,
    /// weight of half-perimeter wirelength (per mm) against the halo overlap (per mm^2) (default 0.25)
    pub wirelength_weight: Option<f64>,
    /// passes over the movable footprints (default 24)
    pub rounds: Option<usize>,
    /// nets with more pads than this are left out of the wirelength (rails; default 16)
    pub max_net_pads: Option<usize>,
}

/// `[gate]`: thresholds of `kopt gate` (port of `scripts/final_gate.py`) and of the route acceptance.
#[derive(Clone, Debug, Deserialize, Serialize, PartialEq, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct GateCfg {
    /// most unrouted connections allowed on the final board (`kopt gate`, default 0)
    pub max_unrouted: Option<usize>,
    /// references allowed on the bottom side (pattern; alias: `[side] bottom_allow`)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub bottom_allow: Option<String>,
    /// also allow every part already on the bottom of the base board
    pub bottom_allow_current: bool,
    /// footprints that may move (pattern; default `(C|R|L|FB|D|TP)\d+`)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub movable: Option<String>,
    /// largest move of a movable footprint, mm
    pub max_move: f64,
    /// every via must be a through via (JLC-style fab)
    pub through_only: bool,
    /// DRC violation types whose new occurrences do not fail the gate
    pub allow_drc_types: Vec<String>,
    /// checks `kopt gate` runs (names of the check registry, `kopt check --list`)
    pub checks: Vec<String>,
}
impl Default for GateCfg {
    fn default() -> Self {
        GateCfg {
            max_unrouted: None,
            bottom_allow: None,
            bottom_allow_current: false,
            movable: None,
            max_move: 1.0,
            through_only: true,
            allow_drc_types: vec![],
            checks: vec!["drc".into(), "parity".into(), "unrouted".into(), "reload".into(), "sides".into(), "vias".into(), "moves".into()],
        }
    }
}

/// `[check.*]`: per-check options. Known checks are typed; later phases add theirs (P3 `length`, P4 `power`, `bom`).
#[derive(Clone, Debug, Deserialize, Serialize, Default, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct CheckCfg {
    pub drc: DrcCheckCfg,
    pub parity: ParityCheckCfg,
    pub unrouted: UnroutedCheckCfg,
    pub length: LengthCheckCfg,
    /// `kopt check power` (P3b)
    pub power: PowerCheckCfg,
    /// `kopt check bom` (P3b)
    pub bom: BomCheckCfg,
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct DrcCheckCfg {
    /// refill zones before the DRC (`kicad-cli pcb drc --refill-zones`)
    pub refill: bool,
    /// without a base board: the most DRC errors allowed (warnings never fail)
    pub max_errors: usize,
    /// violation types ignored by the verdict
    pub ignore_types: Vec<String>,
}
impl Default for DrcCheckCfg {
    fn default() -> Self {
        DrcCheckCfg { refill: true, max_errors: 0, ignore_types: vec![] }
    }
}

#[derive(Clone, Debug, Deserialize, Serialize, Default, PartialEq, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct ParityCheckCfg {
    /// most schematic-parity issues allowed (without a base board)
    pub max_issues: usize,
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct UnroutedCheckCfg {
    /// `kicad` (pcbnew connectivity with zones refilled, as `scripts/kicad_unrouted.py`) | `drc` (the DRC's
    /// unconnected items, no Python needed)
    pub source: String,
    /// most unrouted connections allowed without a base board (default: `[gate] max_unrouted`, else 0)
    pub max: Option<usize>,
}
impl Default for UnroutedCheckCfg {
    fn default() -> Self {
        UnroutedCheckCfg { source: "kicad".into(), max: None }
    }
}

// ------------------------------------------------------------------------------------------- length (P3)

/// `[check.length]`: options of `kopt check length`.
#[derive(Clone, Debug, Deserialize, Serialize, Default, PartialEq, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct LengthCheckCfg {
    /// rule pack: a TOML file with a `[length]` section (`[[length.group]]` ...), relative to the config file's
    /// directory; `--rules FILE` wins. Without either, the config's own `[length]` section is used.
    pub rules: Option<String>,
}

/// `[length]`: length / skew rule groups for `kopt check length` and `kopt tune` (rule packs: `rules/*.toml`).
///
/// A member is a net matching a group's `nets` with a pad on a `from` footprint; it is measured from that pad to
/// every pad of a `to` footprint on the net (each such branch is checked; T topologies branch by branch), through
/// populated series resistors (`series_refs`, value <= `series_max` ohm) when the net reaches no `to` part itself.
/// The length is the shortest connected routed path: tracks and arcs plus via barrels (stackup distance between the
/// copper mid-planes where the path enters and leaves the via); stubs are off the path and reported separately.
#[derive(Clone, Debug, Deserialize, Serialize, PartialEq, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct LengthCfg {
    /// unit of every length in this section: `mm` | `mil` | `in`
    pub unit: String,
    /// footprints where the paths start (pattern; default `U1`)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub from: Option<String>,
    /// footprints where the paths end (pattern; default `U\d+`); footprints matching `from` are never ends
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub to: Option<String>,
    /// series parts walked through (pattern on the reference; default `R\d+`)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub series_refs: Option<String>,
    /// largest series resistor walked through, ohm (22R / 33R terminations, 0R links)
    pub series_max: f64,
    /// nets a series part never leads to (pattern; default power and ground names)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub power_nets: Option<String>,
    /// when a track end or via joins a pad: `inside` (the end point lies inside the pad outline: pcbnew `HitTest`,
    /// the checklist pytest), `overlap` (its copper overlaps the pad: KiCad's connectivity), `auto` (default:
    /// `inside`, and `overlap` for a pad that nothing of the net lies inside, lesson E69)
    pub pad_hit: String,
    /// net-name suffix pairs that make two members a differential pair (P first)
    pub pair_suffixes: Vec<[String; 2]>,
    pub group: Vec<LengthGroup>,
}
impl Default for LengthCfg {
    fn default() -> Self {
        LengthCfg {
            unit: "mm".into(),
            from: None,
            to: None,
            series_refs: None,
            series_max: 100.0,
            power_nets: None,
            pad_hit: "auto".into(),
            pair_suffixes: vec![["_P".into(), "_N".into()], ["+".into(), "-".into()], ["P".into(), "N".into()]],
            group: vec![],
        }
    }
}

/// `[[length.group]]`: one group of members and its rules (lengths in the section's `unit`). Rules read strictly:
/// `match` is the spread (longest - shortest) of the group, per far-end part.
#[derive(Clone, Debug, Deserialize, Serialize, Default, PartialEq, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct LengthGroup {
    pub name: String,
    /// member nets (pattern, matched against the full or the short net name)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub nets: Option<String>,
    /// overrides `[length] from` / `to` for this group
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub from: Option<String>,
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub to: Option<String>,
    /// every member at most / at least this long
    pub max: Option<f64>,
    pub min: Option<f64>,
    /// spread of the group (longest - shortest member) at most this
    #[serde(rename = "match")]
    pub match_: Option<f64>,
    /// P/N of every differential pair of the group (see `pair_suffixes`) within this of each other
    pub pair_match: Option<f64>,
    /// reference group (`ref`): its shortest member to the same far-end part is the reference length R
    #[serde(rename = "ref")]
    pub reference: Option<String>,
    /// every member at most R + `ref_max` (e.g. 0: no longer than the clock)
    pub ref_max: Option<f64>,
    /// every member at least R + `ref_min` (e.g. -200 mil)
    pub ref_min: Option<f64>,
    /// the group's own clock member (pattern): every other member within `clock_match` of it
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub clock: Option<String>,
    pub clock_match: Option<f64>,
    /// `kopt tune`: tune the members to this length (default: derived from the rules)
    pub target: Option<f64>,
    /// `kopt tune`: leave this group alone (it is still checked, and still a reference)
    pub no_tune: bool,
}

/// `[tune]`: the accordion / trombone tuner of `kopt tune` (lengths in mm).
#[derive(Clone, Debug, Deserialize, Serialize, PartialEq, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct TuneCfg {
    /// copper layers the tuner may meander on (canonical `In2.Cu` or user names; empty: every copper layer)
    pub layers: Vec<String>,
    /// largest meander amplitude (leg height)
    pub amplitude: f64,
    /// edge-to-edge gap between accordion legs (mm; the guide's 3x the 0.1 mm DDR width)
    pub gap: f64,
    /// extra clearance on top of the board rules for new copper
    pub margin: f64,
    /// centre line of new copper to the net's own other copper (no T shortcut: KiCad and the length model would
    /// connect copper that touches, lesson E65)
    pub own_clearance: f64,
    /// no meander leg closer than this to a segment end
    pub end_margin: f64,
    /// most length added to one net per round-robin turn (neighbours share a corridor)
    pub turn_cap: f64,
    /// round-robin rounds
    pub rounds: usize,
    /// zones of these nets are refilled around new copper (pattern; default `GND`); other nets' fills are obstacles
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub yield_zones: Option<String>,
    /// prefer meanders near this point [x, y] (mm)
    pub toward: Option<[f64; 2]>,
    /// differential pairs: `auto` (coupled meanders where P and N run parallel, else P / N as singles to one
    /// target) | `coupled` | `single`
    pub pair: String,
    /// trombones off a via fanout track where no accordion fits (lesson E65)
    pub viatromb: bool,
    /// shorten: replace old 45-degree sawtooth tuning runs by a straight line when it is clear (lesson E63)
    pub unzig: bool,
    /// margin kept from the band edges when the targets are derived from the rules (fraction of the tolerance)
    pub band_margin: f64,
    /// two-way matching: before meandering, re-route alone each member that is more than its group's tolerance
    /// above the group's shortest member (or above `max` / `target`), kept when shorter (`tune::shorten`;
    /// `kopt tune --shorten`; default off)
    pub shorten: bool,
}
impl Default for TuneCfg {
    fn default() -> Self {
        TuneCfg {
            layers: vec![],
            amplitude: 2.5,
            gap: 0.3,
            margin: 0.01,
            own_clearance: 0.25,
            end_margin: 0.35,
            turn_cap: 2.0,
            rounds: 40,
            yield_zones: None,
            toward: None,
            pair: "auto".into(),
            viatromb: true,
            unzig: true,
            band_margin: 0.25,
            shorten: false,
        }
    }
}

/// A rule pack file: only a `[length]` section.
#[derive(Clone, Debug, Deserialize, Serialize, Default, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct RulePack {
    pub length: LengthCfg,
}

impl LengthCfg {
    /// mm per unit of `unit`
    pub fn scale(&self) -> anyhow::Result<f64> {
        Ok(match self.unit.as_str() {
            "mm" => 1.0,
            "mil" => 0.0254,
            "in" => 25.4,
            u => anyhow::bail!("length.unit = {u:?}: mm | mil | in"),
        })
    }

    /// The same rules in mm (`unit = "mm"`).
    pub fn in_mm(&self) -> anyhow::Result<LengthCfg> {
        let k = self.scale()?;
        let mut c = self.clone();
        c.unit = "mm".into();
        for g in c.group.iter_mut() {
            for v in [&mut g.max, &mut g.min, &mut g.match_, &mut g.pair_match, &mut g.ref_max, &mut g.ref_min, &mut g.clock_match, &mut g.target] {
                if let Some(x) = v.as_mut() {
                    *x *= k;
                }
            }
        }
        Ok(c)
    }

    /// Load a rule pack (`@file` patterns relative to its directory), validated.
    pub fn load_pack(path: &Path) -> anyhow::Result<LengthCfg> {
        let t = std::fs::read_to_string(path).map_err(|e| anyhow::anyhow!("rule pack {}: {e}", path.display()))?;
        let mut p: RulePack = toml::from_str(&t).map_err(|e| anyhow::anyhow!("rule pack {}: {e}", path.display()))?;
        if let Some(d) = path.parent() {
            for f in p.length.patterns_mut() {
                resolve_at(f, d);
            }
        }
        p.length.validate().map_err(|e| anyhow::anyhow!("rule pack {}: {e:#}", path.display()))?;
        Ok(p.length)
    }

    fn patterns_mut(&mut self) -> Vec<&mut Option<String>> {
        let mut v = vec![&mut self.from, &mut self.to, &mut self.series_refs, &mut self.power_nets];
        for g in self.group.iter_mut() {
            v.extend([&mut g.nets, &mut g.from, &mut g.to, &mut g.clock]);
        }
        v
    }

    pub fn validate(&mut self) -> anyhow::Result<()> {
        self.scale()?;
        anyhow::ensure!(["auto", "overlap", "inside"].contains(&self.pad_hit.as_str()), "length.pad_hit = {:?}: auto | inside | overlap", self.pad_hit);
        for p in self.patterns_mut().into_iter().flatten() {
            rx(p).map_err(|e| anyhow::anyhow!("pattern {p:?}: {e}"))?;
        }
        let names: Vec<&str> = self.group.iter().map(|g| g.name.as_str()).collect();
        for (i, g) in self.group.iter().enumerate() {
            anyhow::ensure!(!g.name.is_empty(), "length.group[{i}]: no name");
            anyhow::ensure!(names.iter().filter(|n| **n == g.name).count() == 1, "length.group {:?}: name used twice", g.name);
            anyhow::ensure!(g.nets.is_some(), "length.group {:?}: no nets", g.name);
            if let Some(r) = &g.reference {
                anyhow::ensure!(names.contains(&r.as_str()) && r != &g.name, "length.group {:?}: ref {r:?} is not another group", g.name);
            }
            anyhow::ensure!(g.reference.is_some() || (g.ref_max.is_none() && g.ref_min.is_none()), "length.group {:?}: ref_max / ref_min need ref", g.name);
            anyhow::ensure!(g.clock.is_some() == g.clock_match.is_some(), "length.group {:?}: clock and clock_match go together", g.name);
        }
        Ok(())
    }
}

impl TuneCfg {
    pub fn validate(&self) -> anyhow::Result<()> {
        anyhow::ensure!(["auto", "coupled", "single"].contains(&self.pair.as_str()), "tune.pair = {:?}: auto | coupled | single", self.pair);
        anyhow::ensure!(self.amplitude > 0.0 && self.gap > 0.0 && self.turn_cap > 0.0, "tune: amplitude, gap and turn_cap must be > 0");
        if let Some(p) = &self.yield_zones {
            rx(p).map_err(|e| anyhow::anyhow!("tune.yield_zones {p:?}: {e}"))?;
        }
        Ok(())
    }
}

/// `@rel/path` -> `@<dir>/rel/path`.
fn resolve_at(p: &mut Option<String>, dir: &Path) {
    if let Some(s) = p.as_mut() {
        if let Some(f) = s.strip_prefix('@') {
            if Path::new(f).is_relative() {
                *s = format!("@{}", dir.join(f).display());
            }
        }
    }
}

/// `[kicad]`: tool locations (see `kicad::locate`). These keys name programs kopt executes, so they are honoured
/// only from a trusted source: `--config FILE`, the user-level config (`$XDG_CONFIG_HOME/kopt/config.toml`) or,
/// with `--trust-project-config`, the board's own `kopt.toml`. In an auto-discovered project config they are
/// ignored with a warning ([`Config::strip_untrusted`]); a downloaded project cannot make kopt run its binaries.
/// Paths must be absolute.
#[derive(Clone, Debug, Deserialize, Serialize, Default, PartialEq, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct KicadCfg {
    /// kicad-cli executable
    pub cli: Option<String>,
    /// a python with pcbnew importable (KiCad's own)
    pub python: Option<String>,
    /// PYTHONPATH for `python` (e.g. KiCad's site-packages)
    pub pythonpath: Option<String>,
}

impl KicadCfg {
    /// Executables and Python paths must be absolute (a relative path would resolve against wherever kopt runs).
    pub fn validate(&self) -> anyhow::Result<()> {
        for (k, v) in [("kicad.cli", &self.cli), ("kicad.python", &self.python)] {
            if let Some(p) = v {
                anyhow::ensure!(Path::new(p).is_absolute(), "{k} = {p:?}: must be an absolute path");
            }
        }
        if let Some(pp) = &self.pythonpath {
            for d in std::env::split_paths(pp) {
                anyhow::ensure!(d.is_absolute(), "kicad.pythonpath entry {:?}: must be an absolute path", d.display());
            }
        }
        Ok(())
    }
}

/// The user-level config file: `$XDG_CONFIG_HOME/kopt/config.toml`, else `~/.config/kopt/config.toml`.
pub fn user_config_path() -> Option<PathBuf> {
    let base = std::env::var_os("XDG_CONFIG_HOME").filter(|s| !s.is_empty()).map(PathBuf::from).filter(|p| p.is_absolute())
        .or_else(|| std::env::var_os("HOME").filter(|s| !s.is_empty()).map(|h| PathBuf::from(h).join(".config")))?;
    Some(base.join("kopt").join("config.toml"))
}

/// The `[kicad]` section of the user-level config (trusted: the user's own file); defaults when there is none.
pub fn user_kicad() -> anyhow::Result<KicadCfg> {
    match user_config_path().filter(|p| p.is_file()) {
        Some(p) => {
            let mut c = Config::load(Some(&p))?;
            c.validate().map_err(|e| anyhow::anyhow!("{}: {e:#}", p.display()))?;
            Ok(c.kicad)
        }
        None => Ok(KicadCfg::default()),
    }
}

// ------------------------------------------------------------------------------------------- P3b / P4: power
/// `[stackup]`: copper of the board stackup, for IPC-2221 (P4). `preset = "jlc-6l"` is JLCPCB's standard 6-layer
/// JLC06161H-3313 (outer 1 oz = 0.035 mm, inner 0.5 oz = 0.0175 mm); explicit `outer_mm` / `inner_mm` win over the
/// preset. Without a preset or values: 1 oz outer / 0.5 oz inner.
#[derive(Clone, Debug, Deserialize, Serialize, Default, PartialEq, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct StackupCfg {
    /// `jlc-6l` (JLC06161H-3313) | `1oz` (all layers 1 oz) | `2oz-outer` (2 oz outer, 1 oz inner)
    pub preset: Option<String>,
    /// outer (F.Cu / B.Cu) copper thickness, mm
    pub outer_mm: Option<f64>,
    /// inner copper thickness, mm
    pub inner_mm: Option<f64>,
}

/// The stackup presets: name -> (outer mm, inner mm, description).
pub const STACKUP_PRESETS: [(&str, f64, f64, &str); 3] = [
    ("jlc-6l", 0.035, 0.0175, "JLCPCB standard 6-layer JLC06161H-3313: outer 1 oz, inner 0.5 oz"),
    ("1oz", 0.035, 0.035, "1 oz on every layer"),
    ("2oz-outer", 0.070, 0.035, "2 oz outer, 1 oz inner"),
];

impl StackupCfg {
    /// (outer mm, inner mm) of `preset` (the CLI's `--stackup` wins over the config's preset).
    pub fn resolve(&self, preset: Option<&str>) -> anyhow::Result<(f64, f64)> {
        let name = preset.or(self.preset.as_deref());
        let (mut o, mut i) = (0.035, 0.0175);
        if let Some(n) = name {
            let p = STACKUP_PRESETS.iter().find(|p| p.0 == n).ok_or_else(|| {
                anyhow::anyhow!("stackup preset {n:?}: one of {}", STACKUP_PRESETS.iter().map(|p| p.0).collect::<Vec<_>>().join(", "))
            })?;
            (o, i) = (p.1, p.2);
        }
        // explicit values win over the config preset, not over a CLI preset
        if preset.is_none() {
            o = self.outer_mm.unwrap_or(o);
            i = self.inner_mm.unwrap_or(i);
        }
        anyhow::ensure!(o > 0.0 && i > 0.0, "stackup copper thickness must be positive ({o} / {i} mm)");
        Ok((o, i))
    }
}

/// `[power]`: rails and IPC-2221 defaults.
#[derive(Clone, Debug, Deserialize, Serialize, PartialEq, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct PowerCfg {
    /// allowed temperature rise, °C (default 10; a rail's `dt` wins)
    pub dt: f64,
    /// via barrel plating thickness, mm (via ampacity; default 0.025)
    pub via_plating: f64,
    /// board minimum track width, mm (generated rules never go below it; default 0.05)
    pub min_width: f64,
    pub rails: BTreeMap<String, RailCfg>,
}
impl Default for PowerCfg {
    fn default() -> Self {
        PowerCfg { dt: 10.0, via_plating: 0.025, min_width: 0.05, rails: BTreeMap::new() }
    }
}

/// `[power.rails.<name>]`: one power rail. Pad specs are `REF` (every pad of REF on the net), `REF.PAD` or `=VALUE`
/// (every footprint with that value).
#[derive(Clone, Debug, Default, Deserialize, Serialize, PartialEq, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct RailCfg {
    /// the net (full name, e.g. `+3V3` or `/PWR 3V3, 1V375/PHASE1_3V3`)
    pub net: String,
    /// rated (maximum) current, A: the basis of the width rules and of the check
    pub current: f64,
    /// expected load current, A (reported beside the rated one; default = `current`)
    pub realistic: Option<f64>,
    /// allowed temperature rise, °C (default `[power] dt`)
    pub dt: Option<f64>,
    /// source pads (regulator output, inductor pad, connector)
    pub source: Vec<String>,
    /// load pads: one cluster named `loads` (alternative or addition to `clusters`)
    pub loads: Vec<String>,
    /// named load clusters, each checked separately (a union of sinks hides narrow branches, E72)
    pub clusters: BTreeMap<String, ClusterCfg>,
    /// raster pitch of the neck analysis, mm (default: 1/12 of the outer rule width, 0.025 .. 0.1)
    pub pitch: Option<f64>,
    /// copper within this distance of a source / load pad inside its courtyard is free (neck-down), mm (default 1.0)
    pub exempt_mm: Option<f64>,
    /// copper within this distance of a via ring is free (current spreading at the barrel), mm (default 0.5)
    pub via_exempt_mm: Option<f64>,
    /// generate width rules for this rail (`kopt power rules`; default true)
    pub rules: Option<bool>,
}

/// One named load cluster of a rail.
#[derive(Clone, Debug, Default, Deserialize, Serialize, PartialEq, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct ClusterCfg {
    pub loads: Vec<String>,
    /// the cluster's current, A (default: the rail's `current`)
    pub current: Option<f64>,
}

/// `[check.power]`
#[derive(Clone, Debug, Default, Deserialize, Serialize, PartialEq, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct PowerCheckCfg {
    /// only these rails (pattern on the rail name; default all)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub rails: Option<String>,
    /// via ampacity below the cluster current fails the rail too (default false: reported only, as test_power_copper.py)
    pub via_fail: bool,
    /// analyse this copper dump (the helper's `power_dump` JSON, relative to the config file) instead of refilling and
    /// dumping the board (reproducible runs, tests)
    pub dump: Option<String>,
    /// rails analysed in parallel (default: rayon's thread count)
    pub jobs: Option<usize>,
}

/// `[check.bom]`: assembly BOM checks against an offline part-class table (no network).
#[derive(Clone, Debug, Deserialize, Serialize, PartialEq, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct BomCheckCfg {
    /// the footprint / symbol field holding the LCSC part number
    pub field: String,
    /// well-formed part numbers (pattern; default `C\d+`)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub number: Option<String>,
    /// offline class table (CSV with columns `lcsc`, `class` and optionally `stock`, `mpn`, `checked`); relative to
    /// the config file. Example data only: refresh it from the supplier before ordering.
    pub table: Option<String>,
    /// parts not placed by the assembler (pattern on the reference; hand-assembled parts)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub exclude: Option<String>,
    /// bare-copper parts (pattern on the reference; default `(TP|FID|MH)\d+`)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub bare: Option<String>,
    /// bare-copper footprints (pattern on the footprint name, e.g. `.*Tag-Connect.*`)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub bare_footprint: Option<String>,
    /// parts that must be of class `basic_class` (pattern on the reference, e.g. `(R|C|D)\d+`; default none)
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub basic_only: Option<String>,
    /// the table's class value for basic parts (default `base`)
    pub basic_class: String,
    /// stock below this fails (when the table has a `stock` column; default: stock is reported only)
    pub min_stock: Option<u64>,
    /// owner-accepted exceptions
    pub exceptions: Vec<BomException>,
}
impl Default for BomCheckCfg {
    fn default() -> Self {
        BomCheckCfg {
            field: "LCSC".into(),
            number: None,
            table: None,
            exclude: None,
            bare: None,
            bare_footprint: None,
            basic_only: None,
            basic_class: "base".into(),
            min_stock: None,
            exceptions: vec![],
        }
    }
}

/// An owner-accepted BOM exception: `ref` (and optionally the part number) is not held to the class / stock rules.
#[derive(Clone, Debug, Default, Deserialize, Serialize, PartialEq, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct BomException {
    #[serde(rename = "ref")]
    pub reference: String,
    pub lcsc: Option<String>,
    pub reason: String,
}

/// `[side]` (Python-only; `bottom_allow` is the alias of `[gate] bottom_allow`).
#[derive(Clone, Debug, Deserialize, Serialize, Default, PartialEq, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct SideCfg {
    /// `top-only` | `any`
    pub rule: Option<String>,
    #[serde(deserialize_with = "de_pattern")]
    #[schemars(with = "Option<PatternSchema>")]
    pub bottom_allow: Option<String>,
}

impl Config {
    /// Load `path` (None: the defaults). `@file` patterns are resolved against the file's directory.
    pub fn load(path: Option<&Path>) -> anyhow::Result<Config> {
        match path {
            Some(p) if p.exists() => {
                let t = std::fs::read_to_string(p)?;
                let mut c = Config::parse(&t).map_err(|e| anyhow::anyhow!("{}: {e}", p.display()))?;
                c.path = Some(p.display().to_string());
                let v: toml::Value = toml::from_str(&t)?;
                c.raw = serde_json::to_value(v).ok();
                if let Some(d) = p.parent() {
                    c.resolve_files(d);
                }
                Ok(c)
            }
            Some(p) => anyhow::bail!("config not found: {}", p.display()),
            None => Ok(Config::default()),
        }
    }

    /// Parse TOML text (no `@file` resolution).
    pub fn parse(text: &str) -> anyhow::Result<Config> {
        Ok(toml::from_str(text)?)
    }

    /// `[gate] bottom_allow`, else its alias `[side] bottom_allow`.
    pub fn bottom_allow(&self) -> Option<&str> {
        self.gate.bottom_allow.as_deref().or(self.side.bottom_allow.as_deref())
    }

    /// Every pattern field of the schema (for `@file` resolution and validation).
    fn patterns_mut(&mut self) -> Vec<&mut Option<String>> {
        let mut v: Vec<&mut Option<String>> = vec![];
        for r in self.rules.region.iter_mut() {
            v.push(&mut r.nets);
            v.push(&mut r.footprints);
        }
        let f = &mut self.fine_escape;
        v.extend([&mut f.nets, &mut f.hard_nets, &mut f.soft_nets, &mut f.protect_nets]);
        if let Some(r) = f.reduce_vias.as_mut() {
            v.push(&mut r.nets);
        }
        v.extend([&mut self.spread.movable, &mut self.spread.freeze, &mut self.place.movable, &mut self.place.freeze, &mut self.perimeter.connectors]);
        let l = &mut self.loops;
        v.extend([&mut l.ground, &mut l.power, &mut l.connectors, &mut l.tvs, &mut l.ignore]);
        v.extend([&mut self.route.nets, &mut self.gate.bottom_allow, &mut self.gate.movable, &mut self.side.bottom_allow]);
        v.extend(self.length.patterns_mut());
        v.push(&mut self.tune.yield_zones);
        let b = &mut self.check.bom;
        v.extend([&mut self.check.power.rails, &mut b.number, &mut b.exclude, &mut b.bare, &mut b.bare_footprint, &mut b.basic_only]);
        v
    }

    /// `@rel/path` -> `@<dir>/rel/path` in every pattern field (divergence 12).
    pub fn resolve_files(&mut self, dir: &Path) {
        if let Some(tb) = self.check.power.dump.as_mut() {
            if Path::new(tb.as_str()).is_relative() {
                *tb = dir.join(tb.as_str()).display().to_string();
            }
        }
        if let Some(tb) = self.check.bom.table.as_mut() {
            if Path::new(tb.as_str()).is_relative() {
                *tb = dir.join(tb.as_str()).display().to_string();
            }
        }
        for p in self.patterns_mut() {
            if let Some(s) = p.as_mut() {
                if let Some(f) = s.strip_prefix('@') {
                    if Path::new(f).is_relative() {
                        *s = format!("@{}", dir.join(f).display());
                    }
                }
            }
        }
    }

    /// Compile every pattern (errors name the bad one) and check the enumerated strings.
    pub fn validate(&mut self) -> anyhow::Result<()> {
        for p in self.patterns_mut().into_iter().flatten() {
            rx(p).map_err(|e| anyhow::anyhow!("pattern {p:?}: {e}"))?;
        }
        anyhow::ensure!(["netclass", "max"].contains(&self.rules.dru_clearance.as_str()), "rules.dru_clearance = {:?}: netclass | max", self.rules.dru_clearance);
        anyhow::ensure!(["minimum", "largest"].contains(&self.rules.derive_via.as_str()), "rules.derive_via = {:?}: minimum | largest", self.rules.derive_via);
        anyhow::ensure!(["soft", "strict", "off"].contains(&self.route.never_worse.as_str()), "route.never_worse = {:?}: soft | strict | off", self.route.never_worse);
        crate::zoo::stages::spread::SpreadParams::default().merged(&self.spread)?;
        crate::placement::PlaceParams::new(self)?;
        crate::placement::loops::LoopParams::new(self)?;
        crate::placement::perimeter::EdgeParams::new(self)?;
        anyhow::ensure!(["kicad", "drc"].contains(&self.check.unrouted.source.as_str()), "check.unrouted.source = {:?}: kicad | drc", self.check.unrouted.source);
        crate::zoo::arena::BudgetSpec::parse(&self.route.budget)?;
        self.stackup.resolve(None)?;
        anyhow::ensure!(self.power.dt > 0.0 && self.power.via_plating > 0.0 && self.power.min_width >= 0.0, "power: dt and via_plating must be positive");
        for (n, r) in &self.power.rails {
            anyhow::ensure!(!r.net.is_empty(), "power.rails.{n}: net is required");
            anyhow::ensure!(r.current > 0.0, "power.rails.{n}: current must be positive");
            anyhow::ensure!(r.dt.map(|d| d > 0.0).unwrap_or(true), "power.rails.{n}: dt must be positive");
            anyhow::ensure!(!r.source.is_empty(), "power.rails.{n}: source is required");
            for (c, cl) in &r.clusters {
                anyhow::ensure!(!cl.loads.is_empty(), "power.rails.{n}.clusters.{c}: loads is required");
                anyhow::ensure!(cl.current.map(|i| i > 0.0).unwrap_or(true), "power.rails.{n}.clusters.{c}: current must be positive");
            }
        }
        self.kicad.validate()?;
        self.length.validate()?;
        self.tune.validate()?;
        Ok(())
    }

    /// Remove the keys that name programs or Python paths (`[kicad] cli / python / pythonpath`) from a config that
    /// was not explicitly trusted; returns the removed keys.
    pub fn strip_untrusted(&mut self) -> Vec<&'static str> {
        let mut v = vec![];
        let k = &mut self.kicad;
        for (name, f) in [("kicad.cli", &mut k.cli), ("kicad.python", &mut k.python), ("kicad.pythonpath", &mut k.pythonpath)] {
            if f.take().is_some() {
                v.push(name);
            }
        }
        v
    }

    /// The JSON schema of `kopt.toml`.
    pub fn schema() -> serde_json::Value {
        serde_json::to_value(schemars::schema_for!(Config)).unwrap_or_default()
    }
}

/// Config discovery (divergence 13): `explicit` (must exist), else `<board dir>/kopt.toml` when it exists.
pub fn discover(explicit: Option<&Path>, board: Option<&Path>) -> Option<PathBuf> {
    if let Some(p) = explicit {
        return Some(p.to_path_buf());
    }
    let dir = board.and_then(|b| if b.is_dir() { Some(b.to_path_buf()) } else { b.parent().map(|d| d.to_path_buf()) })?;
    let dir = if dir.as_os_str().is_empty() { PathBuf::from(".") } else { dir };
    let p = dir.join("kopt.toml");
    p.exists().then_some(p)
}

/// Compile a user regex for full matching. `@file` loads one pattern per line (OR-ed).
pub fn rx(pattern: &str) -> anyhow::Result<Regex> {
    let p = if let Some(f) = pattern.strip_prefix('@') {
        let t = std::fs::read_to_string(f).map_err(|e| anyhow::anyhow!("pattern file {f}: {e}"))?;
        t.lines().map(|l| l.trim()).filter(|l| !l.is_empty() && !l.starts_with('#')).map(|l| format!("(?:{})", l)).collect::<Vec<_>>().join("|")
    } else {
        pattern.to_string()
    };
    Ok(Regex::new(&format!("^(?:{})$", p))?)
}

pub fn short_net(name: &str) -> &str {
    name.rsplit('/').next().unwrap_or(name)
}

/// Match a (full-match) regex against the full net name or its short form.
pub fn net_match(r: &Regex, name: &str) -> bool {
    r.is_match(name) || r.is_match(short_net(name))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn repo() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("..")
    }

    #[test]
    fn defaults_and_empty() {
        let mut c = Config::parse("").unwrap();
        assert_eq!(c.route.preset, "best");
        assert_eq!(c.route.budget, "size");
        assert!(c.rules.derive_regions);
        assert_eq!(c.gate.max_move, 1.0);
        assert!(c.check.drc.refill);
        c.validate().unwrap();
    }

    #[test]
    fn unknown_keys_are_errors() {
        assert!(Config::parse("[route]\npreset = 'fast'\nbudgte = 'size'\n").is_err());
        assert!(Config::parse("[nonsense]\nx = 1\n").is_err());
        assert!(Config::parse("[[rules.region]]\nname = 'a'\nfootprint = 'U1'\n").is_err());
        assert!(Config::parse("[fine_escape]\nhard_net = 'X'\n").is_err());
        assert!(Config::parse("[check.drc]\nrefil = true\n").is_err());
        // free-form placeholders accept anything
        // power rails are typed (P4)
        assert!(Config::parse("[power.rails.vdd]\nv = 1.1\n").is_err());
        assert!(Config::parse("[stackup]\npreset = 'jlc-6l'\nouter = 1\n").is_err());
        assert!(Config::parse("[check.bom]\ntabel = 'x.csv'\n").is_err());
        // typed P3 sections
        assert!(Config::parse("[tune]\namplitud = 1\n").is_err());
        assert!(Config::parse("[[length.group]]\nname = 'a'\nnet = 'X'\n").is_err());
        assert!(Config::parse("[check.length]\nrule = 'x'\n").is_err());
    }

    #[test]
    fn enumerated_values_are_checked() {
        assert!(Config::parse("[route]\nnever_worse = 'maybe'\n").unwrap().validate().is_err());
        assert!(Config::parse("[route]\nbudget = 'lots'\n").unwrap().validate().is_err());
        assert!(Config::parse("[route]\nnets = '('\n").unwrap().validate().is_err());
        Config::parse("[route]\nbudget = '2e8'\n").unwrap().validate().unwrap();
    }

    #[test]
    fn pattern_string_or_array() {
        let c = Config::parse("[route]\nnets = ['DRAM_.*', 'USB_D[PN]']\n[gate]\nbottom_allow = 'U1|U2'\n").unwrap();
        let r = rx(c.route.nets.as_deref().unwrap()).unwrap();
        assert!(net_match(&r, "/CPU/DRAM_A4"));
        assert!(net_match(&r, "USB_DP"));
        assert!(!net_match(&r, "USB_DPX"), "anchored");
        assert_eq!(c.bottom_allow(), Some("U1|U2"));
        let one = Config::parse("[fine_escape]\nhard_nets = ['X']\n").unwrap();
        assert_eq!(one.fine_escape.hard_nets.as_deref(), Some("X"));
    }

    #[test]
    fn side_alias() {
        let c = Config::parse("[side]\nrule = 'top-only'\nbottom_allow = 'U1'\n").unwrap();
        assert_eq!(c.bottom_allow(), Some("U1"));
        let c = Config::parse("[side]\nbottom_allow = 'U1'\n[gate]\nbottom_allow = 'U2'\n").unwrap();
        assert_eq!(c.bottom_allow(), Some("U2"), "[gate] wins");
    }

    #[test]
    fn at_file_relative_to_config_dir() {
        let d = std::env::temp_dir().join(format!("kopt-cfg-test-{}", std::process::id()));
        std::fs::create_dir_all(d.join("sub")).unwrap();
        std::fs::write(d.join("sub/nets.txt"), "# comment\nDRAM_.*\n\nUSB_DP\n").unwrap();
        std::fs::write(d.join("kopt.toml"), "[route]\nnets = '@sub/nets.txt'\n").unwrap();
        let mut c = Config::load(Some(&d.join("kopt.toml"))).unwrap();
        let p = c.route.nets.clone().unwrap();
        assert!(p.starts_with('@') && Path::new(&p[1..]).is_absolute(), "{p}");
        c.validate().unwrap();
        let r = rx(&p).unwrap();
        assert!(r.is_match("DRAM_A0") && r.is_match("USB_DP") && !r.is_match("comment"));
        std::fs::remove_dir_all(&d).ok();
    }

    #[test]
    fn discovery() {
        let d = std::env::temp_dir().join(format!("kopt-cfg-disc-{}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        let b = d.join("x.kicad_pcb");
        assert_eq!(discover(None, Some(&b)), None);
        std::fs::write(d.join("kopt.toml"), "").unwrap();
        assert_eq!(discover(None, Some(&b)), Some(d.join("kopt.toml")));
        assert_eq!(discover(None, Some(&d)), Some(d.join("kopt.toml")));
        assert_eq!(discover(Some(Path::new("/x/y.toml")), Some(&b)), Some(PathBuf::from("/x/y.toml")));
        std::fs::remove_dir_all(&d).ok();
    }

    /// Every kopt.toml in the repo loads under the strict schema.
    #[test]
    fn existing_files_load() {
        let r = repo();
        let files = vec![r.join("tests/golden/sample.kopt.toml"), r.join("tests/golden/place_edges.toml")];
        let mut n = 0;
        for f in files.iter().filter(|f| f.exists()) {
            let mut c = Config::load(Some(f)).unwrap_or_else(|e| panic!("{}: {e:#}", f.display()));
            c.validate().unwrap_or_else(|e| panic!("{}: {e:#}", f.display()));
            n += 1;
        }
        // the repo checkout has these files
        assert!(n >= 1 || !r.join("tests/golden").exists(), "{n}");
    }

    #[test]
    fn schema_lists_sections() {
        let s = Config::schema();
        let props = s["properties"].as_object().unwrap();
        for k in ["rules", "route", "gate", "check", "kicad", "tune", "length", "power", "fine_escape", "score", "rank"] {
            assert!(props.contains_key(k), "{k}");
        }
        assert_eq!(s["additionalProperties"], serde_json::json!(false));
    }

    #[test]
    fn tool_keys_are_stripped_from_untrusted_configs_and_must_be_absolute() {
        let mut c = Config::parse("[kicad]\ncli = '/evil/kicad-cli'\npython = '/evil/python'\npythonpath = '/evil'\n[route]\npreset = 'fast'\n").unwrap();
        c.validate().unwrap();
        assert_eq!(c.strip_untrusted(), ["kicad.cli", "kicad.python", "kicad.pythonpath"]);
        assert_eq!(c.kicad, KicadCfg::default());
        assert_eq!(c.route.preset, "fast", "other keys stay");
        assert!(c.strip_untrusted().is_empty());
        assert!(Config::parse("[kicad]\ncli = 'bin/kicad-cli'\n").unwrap().validate().is_err());
        assert!(Config::parse("[kicad]\npython = 'python3'\n").unwrap().validate().is_err());
        assert!(Config::parse("[kicad]\npythonpath = '/ok:rel'\n").unwrap().validate().is_err());
    }

    #[test]
    fn length_groups_units_and_validation() {
        let t = "[length]\nunit = 'mil'\n[[length.group]]\nname = 'clk'\nnets = 'CLK_[PN]'\nmax = 2250\npair_match = 5\n\
                 [[length.group]]\nname = 'addr'\nnets = ['A\\d+', 'BA\\d']\nref = 'clk'\nref_max = 0\nref_min = -200\nmatch = 25\n";
        let mut c = Config::parse(t).unwrap();
        c.validate().unwrap();
        let mm = c.length.in_mm().unwrap();
        assert!((mm.group[0].max.unwrap() - 57.15).abs() < 1e-9);
        assert!((mm.group[1].ref_min.unwrap() + 5.08).abs() < 1e-9);
        assert_eq!(mm.group[1].match_, Some(25.0 * 0.0254));
        assert_eq!(mm.unit, "mm");
        assert!(rx(mm.group[1].nets.as_deref().unwrap()).unwrap().is_match("BA2"));
        for bad in ["[length]\nunit = 'cm'\n", "[[length.group]]\nname = 'a'\nnets = 'X'\nref = 'b'\n", "[[length.group]]\nname = 'a'\nnets = 'X'\nref_max = 0\n",
            "[[length.group]]\nname = 'a'\n", "[[length.group]]\nname = 'a'\nnets = 'X'\n[[length.group]]\nname = 'a'\nnets = 'Y'\n", "[tune]\npair = 'both'\n"] {
            assert!(Config::parse(bad).unwrap().validate().is_err(), "{bad}");
        }
    }

    #[test]
    fn fine_escape_toml_unchanged() {
        let c: Config = toml::from_str("[fine_escape]\nhard_nets = 'DRAM_.*'\n[fine_escape.reduce_vias]\nequal_cap = 4\n").unwrap();
        assert_eq!(c.fine_escape.hard_nets.as_deref(), Some("DRAM_.*"));
        assert_eq!(c.fine_escape.reduce_vias.unwrap().equal_cap, Some(4));
    }

    #[test]
    fn power_rails_stackup_and_bom() {
        let mut c = Config::parse(
            "[stackup]\npreset = 'jlc-6l'\n[power]\ndt = 10\n[power.rails.VIN]\nnet = '+VIN'\ncurrent = 5.0\nsource = ['J4']\nloads = ['U11', 'U13']\n\
             [power.rails.VIN.clusters.u11]\nloads = ['U11']\ncurrent = 1.0\n[check.bom]\ntable = 'classes.csv'\nbasic_only = '(R|C|D)\\\\d+'\n\
             [[check.bom.exceptions]]\nref = 'D4'\nlcsc = 'C1'\nreason = 'owner'\n",
        )
        .unwrap();
        c.validate().unwrap();
        let r = &c.power.rails["VIN"];
        assert_eq!((r.net.as_str(), r.current, r.source.len(), r.clusters["u11"].current), ("+VIN", 5.0, 1, Some(1.0)));
        assert_eq!(c.stackup.resolve(None).unwrap(), (0.035, 0.0175));
        assert_eq!(c.stackup.resolve(Some("2oz-outer")).unwrap(), (0.07, 0.035));
        assert!(c.stackup.resolve(Some("nope")).is_err());
        assert_eq!(c.check.bom.exceptions[0].reference, "D4");
        let s = StackupCfg { preset: Some("jlc-6l".into()), outer_mm: Some(0.07), inner_mm: None };
        assert_eq!(s.resolve(None).unwrap(), (0.07, 0.0175), "explicit values win over the config preset");
        assert!(Config::parse("[power.rails.x]\nnet = 'X'\ncurrent = 0\nsource = ['U1']\n").unwrap().validate().is_err());
        assert!(Config::parse("[power.rails.x]\nnet = 'X'\ncurrent = 1\n").unwrap().validate().is_err(), "source required");
        let sch = Config::schema();
        assert!(sch["properties"].as_object().unwrap().contains_key("stackup"));
    }

    /// The example rail file loads under the strict schema.
    #[test]
    fn example_power_rails_load() {
        let f = repo().join("examples/power.kopt.toml");
        if f.exists() {
            let mut c = Config::load(Some(&f)).unwrap_or_else(|e| panic!("{}: {e:#}", f.display()));
            c.validate().unwrap();
            assert!(c.power.rails.len() >= 3);
        }
    }
}
