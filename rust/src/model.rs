//! BoardModel JSON (written by `kopt.model.extract`, e.g. `kopt inspect` -> work/model.json).
//! Typed with serde; unknown keys are ignored, missing ones default.

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

use crate::geom::P;

#[derive(Clone, Debug, Serialize, Deserialize, Default)]
pub struct PolyH {
    pub outer: Vec<P>,
    #[serde(default)]
    pub holes: Vec<Vec<P>>,
}

#[derive(Clone, Debug, Serialize, Deserialize, Default)]
pub struct Layer {
    pub id: i64,
    pub name: String,
    #[serde(default)]
    pub user: String,
    #[serde(default)]
    pub index: i64,
    #[serde(default)]
    pub z: Option<f64>,
    /// KiCad layer type: "signal" | "power" | "mixed" | "jumper" (None in older models). KiCad's default for every
    /// layer is "signal", so "signal" alone says little; see `zoo::derive::routing_layers`.
    #[serde(default, rename = "type", skip_serializing_if = "Option::is_none")]
    pub kind: Option<String>,
    /// No new signal routing on this copper layer: set by `[route] layers` / `kopt route --layers` (never by the
    /// extractor). False is not serialised, so models and board hashes without the option are unchanged.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub no_route: bool,
}

#[derive(Clone, Debug, Serialize, Deserialize, Default)]
pub struct NetClass {
    pub clearance: Option<f64>,
    pub track: Option<f64>,
    pub via_d: Option<f64>,
    pub via_drill: Option<f64>,
    #[serde(default)]
    pub dp_width: Option<f64>,
    #[serde(default)]
    pub dp_gap: Option<f64>,
}

#[derive(Clone, Debug, Serialize, Deserialize, Default)]
pub struct NetInfo {
    #[serde(default)]
    pub code: i64,
    #[serde(default = "default_class")]
    pub class: String,
}
fn default_class() -> String {
    "Default".into()
}

#[derive(Clone, Debug, Serialize, Deserialize, Default)]
pub struct Pad {
    pub num: String,
    pub net: String,
    pub x: f64,
    pub y: f64,
    #[serde(default)]
    pub w: f64,
    #[serde(default)]
    pub h: f64,
    #[serde(default)]
    pub rot: f64,
    #[serde(default)]
    pub layers: Vec<String>,
    #[serde(default)]
    pub drill: f64,
    #[serde(default)]
    pub drill_y: f64,
    #[serde(default, rename = "type")]
    pub kind: String,
    #[serde(default)]
    pub poly: Option<Vec<P>>,
    /// thermal relief: spoke angle relative to the pad, degrees (90 = "+", 45 = "x"); None in older models
    #[serde(default)]
    pub spoke_angle: Option<f64>,
    /// the pad's own zone connection: -1 inherit from the zone, 0 none, 1 thermal, 2 solid, 3 thermal for THT only
    #[serde(default)]
    pub zone_conn: Option<i64>,
    /// copper outlines per layer when one `poly` does not describe the pad (custom pads of several primitives,
    /// different shapes per layer); ERROR_OUTSIDE polygons, never smaller than the copper. None: `poly` (or the
    /// w x h shape) on every layer.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub polys: Option<BTreeMap<String, Vec<Vec<P>>>>,
    /// the pad's (or its footprint's) own clearance override, mm; applied as at least this clearance to foreign
    /// copper and to its hole (conservative where KiCad lets a smaller override win)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub clearance: Option<f64>,
    /// the pin's name in the schematic symbol (`SW`, `VIN`, `FB`, ...; empty on boards made without a schematic).
    /// Read from the extracted model for the critical-loop detection (`placement/loops.rs`); never written, so it
    /// is not part of the board hash and a model that went through a JSON round trip has it empty.
    #[serde(default, skip_serializing)]
    pub pinfunction: String,
    /// the pin's electrical type in the schematic symbol (`power_in`, `passive`, ...); as `pinfunction`
    #[serde(default, skip_serializing)]
    pub pintype: String,
}

#[derive(Clone, Debug, Serialize, Deserialize, Default)]
pub struct Attrs {
    #[serde(default)]
    pub smd: bool,
    #[serde(default)]
    pub tht: bool,
    #[serde(default)]
    pub board_only: bool,
    #[serde(default)]
    pub exclude_pos: bool,
    #[serde(default)]
    pub exclude_bom: bool,
    #[serde(default)]
    pub dnp: bool,
}

#[derive(Clone, Debug, Serialize, Deserialize, Default)]
pub struct Footprint {
    #[serde(rename = "ref")]
    pub reference: String,
    #[serde(default)]
    pub value: String,
    #[serde(default)]
    pub lib_id: String,
    pub x: f64,
    pub y: f64,
    #[serde(default)]
    pub rot: f64,
    #[serde(default = "side_f")]
    pub side: String,
    #[serde(default)]
    pub locked: bool,
    #[serde(default)]
    pub attrs: Attrs,
    #[serde(default)]
    pub courtyard: Vec<PolyH>,
    #[serde(default)]
    pub bbox: [f64; 4],
    #[serde(default)]
    pub pads: Vec<Pad>,
    #[serde(default)]
    pub rule_areas: Vec<RuleArea>,
}
fn side_f() -> String {
    "F".into()
}

#[derive(Clone, Debug, Serialize, Deserialize, Default)]
pub struct Track {
    pub net: String,
    pub layer: String,
    pub a: P,
    pub b: P,
    pub w: f64,
    #[serde(default)]
    pub locked: bool,
    #[serde(default)]
    pub uuid: Option<String>,
    #[serde(default)]
    pub mid: Option<P>,
}

#[derive(Clone, Debug, Serialize, Deserialize, Default)]
pub struct Via {
    pub net: String,
    pub x: f64,
    pub y: f64,
    pub d: f64,
    pub drill: f64,
    #[serde(default, rename = "type")]
    pub kind: String,
    #[serde(default)]
    pub top: String,
    #[serde(default)]
    pub bot: String,
    #[serde(default)]
    pub locked: bool,
    #[serde(default)]
    pub uuid: Option<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize, Default)]
pub struct Zone {
    pub net: String,
    #[serde(default)]
    pub layers: Vec<String>,
    #[serde(default)]
    pub priority: i64,
    #[serde(default)]
    pub name: String,
    #[serde(default)]
    pub outline: Vec<PolyH>,
    #[serde(default)]
    pub filled: bool,
    /// filled copper per layer name (kopt.model, after a refill); empty for models written before fills existed
    #[serde(default)]
    pub fills: BTreeMap<String, Vec<PolyH>>,
    /// largest local clearance override of the zone (mm), None = net-class clearance applies
    #[serde(default)]
    pub clearance: Option<f64>,
    /// thermal relief of the zone: gap and spoke width (mm), pad connection (0 none, 1 thermal, 2 solid, 3 THT thermal)
    #[serde(default)]
    pub thermal_gap: Option<f64>,
    #[serde(default)]
    pub thermal_width: Option<f64>,
    #[serde(default)]
    pub pad_connection: Option<i64>,
    /// a teardrop (KiCad stores them as zones): copper of its net's tracks, not a plane; its net is not a zone net
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub teardrop: bool,
    /// minimum fill width (mm, KiCad `min_thickness`); None in older models (refill default: 0.25)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_thickness: Option<f64>,
    /// island removal: 0 always, 1 never, 2 below `island_area` (KiCad `island_removal_mode`); None = 0
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub island_mode: Option<i64>,
    /// minimum island area (mm^2) for `island_mode` 2
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub island_area: Option<f64>,
    /// hatched fill (KiCad fill mode 1): the refill treats it as solid
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub hatch: bool,
}

/// Copper graphics (footprint or board shapes and texts on a copper layer) as polygons: obstacles only, they join
/// nothing in the connectivity model. `net_tie`: the nets of a net-tie footprint, which may touch the graphic.
#[derive(Clone, Debug, Serialize, Deserialize, Default, PartialEq)]
pub struct CopperShape {
    #[serde(default)]
    pub net: String,
    pub layer: String,
    pub poly: Vec<P>,
    #[serde(default, rename = "ref")]
    pub reference: String,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub net_tie: Vec<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize, Default, PartialEq)]
pub struct RuleArea {
    #[serde(default)]
    pub name: String,
    #[serde(default)]
    pub layers: Vec<String>,
    #[serde(default)]
    pub outline: Vec<PolyH>,
    #[serde(default)]
    pub no_tracks: bool,
    #[serde(default)]
    pub no_vias: bool,
    #[serde(default)]
    pub no_pads: bool,
    #[serde(default)]
    pub no_zones: bool,
    #[serde(default)]
    pub no_footprints: bool,
}

impl PartialEq for PolyH {
    fn eq(&self, o: &Self) -> bool {
        self.outer == o.outer && self.holes == o.holes
    }
}

/// One Edge.Cuts graphic as drawn (`Model::edge_shapes`). `kind`: `line` (start, end), `arc` (start, mid, end),
/// `circle` (centre, with `r`), `rect` / `poly` (the corners, closed), `bezier` (start, two control points, end).
#[derive(Clone, Debug, Serialize, Deserialize, Default, PartialEq)]
pub struct EdgeShape {
    #[serde(rename = "type")]
    pub kind: String,
    #[serde(default)]
    pub pts: Vec<P>,
    #[serde(default, skip_serializing_if = "is_zero")]
    pub r: f64,
    /// the footprint that owns the graphic (empty: a board graphic)
    #[serde(default, rename = "ref", skip_serializing_if = "String::is_empty")]
    pub reference: String,
}
fn is_zero(v: &f64) -> bool {
    *v == 0.0
}

#[derive(Clone, Debug, Serialize, Deserialize, Default)]
pub struct DruConstraint {
    pub kind: String,
    #[serde(default)]
    pub args: Vec<String>,
    #[serde(default)]
    pub min: Option<f64>,
    #[serde(default)]
    pub opt: Option<f64>,
    #[serde(default)]
    pub max: Option<f64>,
}

#[derive(Clone, Debug, Serialize, Deserialize, Default)]
pub struct DruRule {
    pub name: String,
    #[serde(default)]
    pub condition: String,
    #[serde(default)]
    pub constraints: Vec<DruConstraint>,
    #[serde(default)]
    pub layer: Option<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize, Default)]
pub struct Model {
    #[serde(default)]
    pub board: String,
    #[serde(default)]
    pub kicad: String,
    pub layers: Vec<Layer>,
    #[serde(default)]
    pub thickness: f64,
    pub rules: BTreeMap<String, f64>,
    pub netclasses: BTreeMap<String, NetClass>,
    pub nets: BTreeMap<String, NetInfo>,
    #[serde(default)]
    pub dru: Vec<DruRule>,
    #[serde(default)]
    pub outline: Vec<PolyH>,
    pub outline_bbox: [f64; 4],
    /// Margin-layer graphics (board-level and footprint `PCB_SHAPE`s, stroke and fill included, merged): KiCad's
    /// DRC treats them as board edges for `copper_edge_clearance`, so copper must keep `copper_edge` from them and
    /// stay out of them. Empty in older models and on boards without Margin graphics.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub edge_items: Vec<PolyH>,
    /// The Edge.Cuts graphics as drawn (board and footprint shapes), for the perimeter detector
    /// (`placement::perimeter`), which chains them itself (small gaps bridged, open ends named). `outline` is
    /// KiCad's chaining of the same shapes. Empty in older models. Not part of the board hash (the routers do not
    /// read it; the placement stages read the outline it yields).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub edge_shapes: Vec<EdgeShape>,
    pub footprints: Vec<Footprint>,
    #[serde(default)]
    pub tracks: Vec<Track>,
    #[serde(default)]
    pub vias: Vec<Via>,
    #[serde(default)]
    pub zones: Vec<Zone>,
    #[serde(default)]
    pub rule_areas: Vec<RuleArea>,
    /// copper graphics (`CopperShape`); empty in older models
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub copper: Vec<CopperShape>,
    /// what the extractor found that the model only approximates (counts: teardrop_zones, net_tie_footprints,
    /// multi_shape_pads, custom_pads, padstack_modes, blind_vias, micro_vias, copper_graphics, arcs); for
    /// stratifying results. Not part of the board hash.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub features: BTreeMap<String, i64>,
    /// copper foil thickness (mm) per copper layer from the board stackup (`length.rs`: via barrels run between the
    /// copper mid-planes). Empty in older models and on boards without a stackup. Not part of the board hash (the
    /// router does not read it).
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub copper_thickness: BTreeMap<String, f64>,
}

impl Model {
    pub fn load(path: &std::path::Path) -> anyhow::Result<Model> {
        let t = std::fs::read_to_string(path)?;
        Ok(serde_json::from_str(&t)?)
    }
    pub fn layer_names(&self) -> Vec<String> {
        self.layers.iter().map(|l| l.name.clone()).collect()
    }
    /// pad count per net
    pub fn pad_counts(&self) -> BTreeMap<String, usize> {
        let mut c = BTreeMap::new();
        for f in &self.footprints {
            for p in &f.pads {
                if !p.net.is_empty() {
                    *c.entry(p.net.clone()).or_insert(0) += 1;
                }
            }
        }
        c
    }
    /// Nets that own a (non-teardrop) copper zone.
    pub fn zone_nets(&self) -> std::collections::BTreeSet<String> {
        self.zones.iter().filter(|z| !z.net.is_empty() && !z.teardrop).map(|z| z.net.clone()).collect()
    }
    /// KiCad layer type of copper layer `name` (None: unknown / older model).
    pub fn layer_type(&self, name: &str) -> Option<&str> {
        self.layers.iter().find(|l| l.name == name).and_then(|l| l.kind.as_deref())
    }
}
