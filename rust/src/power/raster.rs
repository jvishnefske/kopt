//! Rasterised copper of one net (port of `power_copper.py` `Raster`): every copper layer becomes a boolean pixel
//! image (pixel (i, j) is centred on (x0 + j p, y0 + i p)); pads become terminal masks, vias discs.
//!
//! Polygons are filled with **Pillow's scanline algorithm, bit for bit** ([`fill_polygon`], Pillow 10.2
//! `ImagingDrawPolygon` / `polygon_generic` for a mode "1" image: vertices truncated to integer pixels, f32 edge
//! slopes, the "discontiguous corner" fix-up), so the masks are the reference script's and the min cut agrees to the
//! pixel. Distances ([`Raster::disc_grow`]) are exact Euclidean (scipy `distance_transform_edt`), labels 8-connected
//! in raster order of first appearance (scipy `ndimage.label` with a 3x3 structure).
use serde::Deserialize;
use std::collections::BTreeMap;

/// `[[outline, hole, ...], ...]`, points in mm.
pub type Polys = Vec<Vec<Vec<[f64; 2]>>>;

/// One pad of a net (the helper's `power_dump`).
#[derive(Clone, Debug, Deserialize)]
pub struct PadDump {
    #[serde(rename = "ref")]
    pub reference: String,
    pub num: String,
    #[serde(default)]
    pub value: String,
    pub x: f64,
    pub y: f64,
    /// 0 = SMD
    pub drill: f64,
    /// pad centre inside its footprint's courtyard
    pub courtyard: bool,
    #[serde(default)]
    pub layers: Vec<String>,
    /// copper polygons per layer; a Vec keeps the dump's (stackup) order
    #[serde(deserialize_with = "ordered_map")]
    pub poly: Vec<(String, Polys)>,
}

impl PadDump {
    pub fn name(&self) -> String {
        format!("{}.{}", self.reference, self.num)
    }
    pub fn poly_on(&self, layer: &str) -> Option<&Polys> {
        self.poly.iter().find(|(l, _)| l == layer).map(|(_, p)| p)
    }
}

#[derive(Clone, Debug, Deserialize)]
pub struct ViaDump {
    pub x: f64,
    pub y: f64,
    pub drill: f64,
    #[serde(default)]
    pub layers: Vec<String>,
    /// annular-ring diameter per layer where the via has a ring
    #[serde(deserialize_with = "ordered_map")]
    pub pad: Vec<(String, f64)>,
}

#[derive(Clone, Debug, Deserialize)]
pub struct NetDump {
    #[serde(deserialize_with = "ordered_map")]
    pub copper: Vec<(String, Polys)>,
    pub pads: Vec<PadDump>,
    pub vias: Vec<ViaDump>,
}

/// The `power_dump` file: copper layer names top to bottom, and the nets.
#[derive(Clone, Debug, Deserialize)]
pub struct Dump {
    pub layers: Vec<String>,
    pub nets: BTreeMap<String, NetDump>,
}

impl Dump {
    /// Parse a `power_dump` file. Numbers are parsed with Rust's correctly rounded `f64` parser: serde_json without
    /// its `float_roundtrip` feature (not enabled crate-wide: the zoo's records depend on its parser) can be 1 ulp off,
    /// which moves raster origins and centroids by 1 ulp and flips a 2-decimal rounding against the reference.
    pub fn parse(text: &str) -> anyhow::Result<Dump> {
        let mut p = JsonParser { s: text.as_bytes(), i: 0, depth: 0 };
        let v = p.value()?;
        p.ws();
        anyhow::ensure!(p.i == p.s.len(), "trailing data at byte {}", p.i);
        Ok(serde_json::from_value(v)?)
    }
}

/// Deepest array/object nesting the `power_dump` reader accepts (a dump nests 7 levels); the limit keeps a hostile
/// file from overflowing the stack in the recursive reader.
const MAX_JSON_DEPTH: usize = 128;

/// A minimal JSON reader (objects, arrays, strings, numbers, literals) with exact number parsing.
struct JsonParser<'a> {
    s: &'a [u8],
    i: usize,
    depth: usize,
}

impl JsonParser<'_> {
    fn ws(&mut self) {
        while self.i < self.s.len() && self.s[self.i].is_ascii_whitespace() {
            self.i += 1;
        }
    }
    fn err<T>(&self, what: &str) -> anyhow::Result<T> {
        anyhow::bail!("power dump: {what} at byte {}", self.i)
    }
    fn value(&mut self) -> anyhow::Result<serde_json::Value> {
        self.ws();
        let Some(&c) = self.s.get(self.i) else { return self.err("unexpected end") };
        if matches!(c, b'{' | b'[') {
            if self.depth >= MAX_JSON_DEPTH {
                return self.err("nested too deep");
            }
            self.depth += 1;
            let v = self.scalar_or_nested(c);
            self.depth -= 1;
            return v;
        }
        self.scalar_or_nested(c)
    }
    fn scalar_or_nested(&mut self, c: u8) -> anyhow::Result<serde_json::Value> {
        use serde_json::Value;
        match c {
            b'{' => {
                self.i += 1;
                let mut m = serde_json::Map::new();
                self.ws();
                if self.s.get(self.i) == Some(&b'}') {
                    self.i += 1;
                    return Ok(Value::Object(m));
                }
                loop {
                    self.ws();
                    let k = self.string()?;
                    self.ws();
                    if self.s.get(self.i) != Some(&b':') {
                        return self.err("expected ':'");
                    }
                    self.i += 1;
                    let v = self.value()?;
                    m.insert(k, v);
                    self.ws();
                    match self.s.get(self.i) {
                        Some(b',') => self.i += 1,
                        Some(b'}') => {
                            self.i += 1;
                            return Ok(Value::Object(m));
                        }
                        _ => return self.err("expected ',' or '}'"),
                    }
                }
            }
            b'[' => {
                self.i += 1;
                let mut a = vec![];
                self.ws();
                if self.s.get(self.i) == Some(&b']') {
                    self.i += 1;
                    return Ok(Value::Array(a));
                }
                loop {
                    a.push(self.value()?);
                    self.ws();
                    match self.s.get(self.i) {
                        Some(b',') => self.i += 1,
                        Some(b']') => {
                            self.i += 1;
                            return Ok(Value::Array(a));
                        }
                        _ => return self.err("expected ',' or ']'"),
                    }
                }
            }
            b'"' => Ok(Value::String(self.string()?)),
            b't' | b'f' | b'n' => {
                for (lit, v) in [("true", Value::Bool(true)), ("false", Value::Bool(false)), ("null", Value::Null)] {
                    if self.s[self.i..].starts_with(lit.as_bytes()) {
                        self.i += lit.len();
                        return Ok(v);
                    }
                }
                self.err("bad literal")
            }
            _ => {
                let st = self.i;
                while self.i < self.s.len() && matches!(self.s[self.i], b'0'..=b'9' | b'-' | b'+' | b'.' | b'e' | b'E') {
                    self.i += 1;
                }
                let t = std::str::from_utf8(&self.s[st..self.i])?;
                if let Ok(n) = t.parse::<i64>() {
                    return Ok(Value::from(n));
                }
                match t.parse::<f64>().ok().and_then(serde_json::Number::from_f64) {
                    Some(n) => Ok(Value::Number(n)),
                    None => self.err("bad number"),
                }
            }
        }
    }
    fn string(&mut self) -> anyhow::Result<String> {
        if self.s.get(self.i) != Some(&b'"') {
            return self.err("expected a string");
        }
        let st = self.i;
        self.i += 1;
        while self.i < self.s.len() {
            match self.s[self.i] {
                b'\\' => self.i += 2,
                b'"' => {
                    self.i += 1;
                    // escapes are rare (net names); let serde_json decode the literal
                    return Ok(serde_json::from_slice(&self.s[st..self.i])?);
                }
                _ => self.i += 1,
            }
        }
        self.err("unterminated string")
    }
}

/// A JSON object as an ordered list of (key, value) (serde_json without `preserve_order` sorts keys).
fn ordered_map<'de, D, T>(d: D) -> Result<Vec<(String, T)>, D::Error>
where
    D: serde::Deserializer<'de>,
    T: Deserialize<'de>,
{
    struct V<T>(std::marker::PhantomData<T>);
    impl<'de, T: Deserialize<'de>> serde::de::Visitor<'de> for V<T> {
        type Value = Vec<(String, T)>;
        fn expecting(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
            f.write_str("an object")
        }
        fn visit_map<A: serde::de::MapAccess<'de>>(self, mut m: A) -> Result<Self::Value, A::Error> {
            let mut v = vec![];
            while let Some((k, x)) = m.next_entry::<String, T>()? {
                v.push((k, x));
            }
            Ok(v)
        }
    }
    d.deserialize_map(V(std::marker::PhantomData))
}

/// A boolean image of the raster's size; `bb` bounds the pixels that may be set (rows i0..i1, cols j0..j1).
#[derive(Clone, Debug)]
pub struct Mask {
    pub w: usize,
    pub h: usize,
    pub px: Vec<bool>,
    bb: Option<(usize, usize, usize, usize)>,
}

impl PartialEq for Mask {
    fn eq(&self, o: &Mask) -> bool {
        self.w == o.w && self.h == o.h && self.px == o.px
    }
}

impl Mask {
    pub fn new(w: usize, h: usize) -> Mask {
        Mask { w, h, px: vec![false; w * h], bb: None }
    }
    #[inline]
    pub fn get(&self, i: usize, j: usize) -> bool {
        self.px[i * self.w + j]
    }
    #[inline]
    pub fn set(&mut self, i: usize, j: usize, v: bool) {
        self.px[i * self.w + j] = v;
        if v {
            self.grow(i, j, i + 1, j + 1);
        }
    }
    fn grow(&mut self, i0: usize, j0: usize, i1: usize, j1: usize) {
        self.bb = Some(match self.bb {
            None => (i0, i1, j0, j1),
            Some((a, b, c, d)) => (a.min(i0), b.max(i1), c.min(j0), d.max(j1)),
        });
    }
    /// set pixels `x0..=x1` of row `y` to `v`
    fn row(&mut self, y: usize, x0: usize, x1: usize, v: bool) {
        let o = y * self.w;
        for p in &mut self.px[o + x0..=o + x1] {
            *p = v;
        }
        if v {
            self.grow(y, x0, y + 1, x1 + 1);
        }
    }
    /// the rows / columns that may hold set pixels (i0, i1, j0, j1), half-open
    pub fn bbox(&self) -> Option<(usize, usize, usize, usize)> {
        self.bb
    }
    pub fn any(&self) -> bool {
        self.iter().next().is_some()
    }
    pub fn count(&self) -> usize {
        self.iter().count()
    }
    /// set pixels (i, j), row-major
    pub fn iter(&self) -> impl Iterator<Item = (usize, usize)> + '_ {
        let (i0, i1, j0, j1) = self.bb.unwrap_or((0, 0, 0, 0));
        (i0..i1).flat_map(move |i| (j0..j1).filter(move |&j| self.px[i * self.w + j]).map(move |j| (i, j)))
    }
    pub fn and(&self, o: &Mask) -> Mask {
        let mut m = Mask::new(self.w, self.h);
        for (i, j) in self.iter() {
            if o.get(i, j) {
                m.set(i, j, true);
            }
        }
        m
    }
    pub fn or_assign(&mut self, o: &Mask) {
        for (i, j) in o.iter() {
            self.set(i, j, true);
        }
    }
    pub fn intersects(&self, o: &Mask) -> bool {
        self.iter().any(|(i, j)| o.get(i, j))
    }
}

// ------------------------------------------------------------------------------------------ Pillow polygon fill

#[derive(Clone, Copy, Debug)]
struct Edge {
    x0: i32,
    y0: i32,
    xmin: i32,
    ymin: i32,
    xmax: i32,
    ymax: i32,
    dx: f32,
}

fn add_edge(x0: i32, y0: i32, x1: i32, y1: i32) -> Edge {
    let (xmin, xmax) = if x0 <= x1 { (x0, x1) } else { (x1, x0) };
    let (ymin, ymax) = if y0 <= y1 { (y0, y1) } else { (y1, y0) };
    let dx = if y0 == y1 { 0.0 } else { (x1 - x0) as f32 / (y1 - y0) as f32 };
    Edge { x0, y0, xmin, ymin, xmax, ymax, dx }
}

/// Pillow `ROUND_UP`: half away from zero (the positive branch adds in f32, the negative one in f64, as the C macro).
fn round_up(f: f32) -> i32 {
    if f >= 0.0 {
        ((f + 0.5f32) as f64).floor() as i32
    } else {
        -((f.abs() as f64) + 0.5).floor() as i32
    }
}

/// Pillow `ROUND_DOWN`: half towards zero.
fn round_down(f: f32) -> i32 {
    if f >= 0.0 {
        ((f - 0.5f32) as f64).ceil() as i32
    } else {
        -((f.abs() as f64) - 0.5).ceil() as i32
    }
}

fn hline(m: &mut Mask, x0: i32, y: i32, x1: i32, v: bool) {
    let (w, h) = (m.w as i32, m.h as i32);
    if y < 0 || y >= h {
        return;
    }
    let x0 = if x0 < 0 {
        0
    } else if x0 >= w {
        return;
    } else {
        x0
    };
    if x1 < 0 {
        return;
    }
    let x1 = x1.min(w - 1);
    if x0 <= x1 {
        m.row(y as usize, x0 as usize, x1 as usize, v);
    }
}

#[inline]
fn edge_x(e: &Edge, y: i32) -> f32 {
    (y - e.y0) as f32 * e.dx + e.x0 as f32
}

/// `ImageDraw.polygon(xy, fill=v)` on a mode "1" image (Pillow 10.2): `xy` in pixel units (floats; truncated to
/// integers as Pillow's `_draw_polygon` does).
pub fn fill_polygon(m: &mut Mask, xy: &[(f64, f64)], v: bool) {
    let p: Vec<(i32, i32)> = xy.iter().map(|&(x, y)| (x as i32, y as i32)).collect();
    let count = p.len();
    if count == 0 {
        return;
    }
    // edge list (ImagingDrawPolygon)
    let mut e: Vec<Edge> = Vec::with_capacity(count);
    let mut i = 0;
    while i + 1 < count {
        let (x0, y0) = p[i];
        let (x1, y1) = p[i + 1];
        if y0 == y1 && i != 0 && y0 == p[i - 1].1 {
            // a horizontal line immediately after another horizontal line
            let px = p[i - 1].0;
            if x1 > x0 && x0 > px {
                if let Some(l) = e.last_mut() {
                    l.xmax = x1;
                }
                i += 1;
                continue;
            } else if x1 < x0 && x0 < px {
                if let Some(l) = e.last_mut() {
                    l.xmin = x1;
                }
                i += 1;
                continue;
            }
        }
        e.push(add_edge(x0, y0, x1, y1));
        i += 1;
    }
    if p[count - 1] != p[0] {
        e.push(add_edge(p[count - 1].0, p[count - 1].1, p[0].0, p[0].1));
    }
    polygon_generic(m, &e, v);
}

fn polygon_generic(m: &mut Mask, e: &[Edge], v: bool) {
    if e.is_empty() {
        return;
    }
    let mut ymin = m.h as i32 - 1;
    let mut ymax = 0i32;
    let mut table: Vec<Edge> = vec![];
    for x in e {
        ymin = ymin.min(x.ymin);
        ymax = ymax.max(x.ymax);
        if x.ymin == x.ymax {
            hline(m, x.xmin, x.ymin, x.xmax, v);
            continue;
        }
        table.push(*x);
    }
    ymin = ymin.max(0);
    ymax = ymax.min(m.h as i32);
    // persistent across scan lines, as Pillow's calloc'ed buffer (the corner fix-up may write a stale slot)
    let mut xx = vec![0f32; table.len() * 2];
    let mut y = ymin;
    while y <= ymax {
        let mut j = 0usize;
        for i in 0..table.len() {
            let cur = table[i];
            if y >= cur.ymin && y <= cur.ymax {
                xx[j] = edge_x(&cur, y);
                j += 1;
                if y == cur.ymax && y < ymax {
                    // needed to draw consistent polygons
                    xx[j] = xx[j - 1];
                    j += 1;
                } else if cur.dx != 0.0 && xx[j - 1].round() == xx[j - 1] {
                    // connect discontiguous corners
                    for k in 0..i {
                        let o = table[k];
                        if (cur.dx > 0.0 && o.dx <= 0.0) || (cur.dx < 0.0 && o.dx >= 0.0) {
                            continue;
                        }
                        if ((y == cur.ymin && y == o.ymin) || (y == cur.ymax && y == o.ymax)) && xx[j - 1] == edge_x(&o, y) {
                            let off = if y == ymax { -1 } else { 1 };
                            let a = edge_x(&cur, y + off);
                            let b = edge_x(&o, y + off);
                            xx[k] = if y == cur.ymax {
                                if cur.dx > 0.0 {
                                    a.max(b) + 1.0
                                } else {
                                    a.min(b) - 1.0
                                }
                            } else if cur.dx > 0.0 {
                                a.min(b)
                            } else {
                                a.max(b) + 1.0
                            };
                            break;
                        }
                    }
                }
            }
        }
        xx[..j].sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let mut i = 1;
        while i < j {
            hline(m, round_up(xx[i - 1]), y, round_down(xx[i]), v);
            i += 2;
        }
        y += 1;
    }
}

// ------------------------------------------------------------------------------------------------- the raster

/// The rasterised copper of one net.
pub struct Raster {
    pub layers: Vec<String>,
    pub p: f64,
    pub x0: f64,
    pub y0: f64,
    pub w: usize,
    pub h: usize,
    /// copper per layer (same order as `layers`)
    pub cu: Vec<Mask>,
}

impl Raster {
    /// `layers`: every copper layer of the board, top to bottom; `margin` mm around the copper.
    pub fn new(net: &NetDump, layers: &[String], pitch: f64, margin: f64) -> Raster {
        let mut xs = (f64::INFINITY, f64::NEG_INFINITY);
        let mut ys = (f64::INFINITY, f64::NEG_INFINITY);
        for (_, polys) in &net.copper {
            for poly in polys {
                for pt in poly.first().into_iter().flatten() {
                    xs = (xs.0.min(pt[0]), xs.1.max(pt[0]));
                    ys = (ys.0.min(pt[1]), ys.1.max(pt[1]));
                }
            }
        }
        if !xs.0.is_finite() {
            xs = (0.0, 0.0);
            ys = (0.0, 0.0);
        }
        let x0 = xs.0 - margin;
        let y0 = ys.0 - margin;
        let w = ((xs.1 + margin - x0) / pitch).ceil() as usize + 1;
        let h = ((ys.1 + margin - y0) / pitch).ceil() as usize + 1;
        let mut r = Raster { layers: layers.to_vec(), p: pitch, x0, y0, w, h, cu: vec![] };
        r.cu = layers.iter().map(|l| net.copper.iter().find(|(k, _)| k == l).map(|(_, p)| r.polys(p)).unwrap_or_else(|| Mask::new(w, h))).collect();
        r
    }

    pub fn layer(&self, name: &str) -> Option<usize> {
        self.layers.iter().position(|l| l == name)
    }

    /// pixel of a point (Python `round`: half to even)
    pub fn ij(&self, x: f64, y: f64) -> (i64, i64) {
        (((y - self.y0) / self.p).round_ties_even() as i64, ((x - self.x0) / self.p).round_ties_even() as i64)
    }

    /// mask of pixels inside `[[outline, hole...], ...]`: outlines filled 1, then their holes 0 (Pillow)
    pub fn polys(&self, polys: &Polys) -> Mask {
        let mut m = Mask::new(self.w, self.h);
        for rings in polys {
            for (k, ring) in rings.iter().enumerate() {
                if ring.len() >= 3 {
                    let xy: Vec<(f64, f64)> = ring.iter().map(|q| ((q[0] - self.x0) / self.p, (q[1] - self.y0) / self.p)).collect();
                    fill_polygon(&mut m, &xy, k == 0);
                }
            }
        }
        m
    }

    /// copper pixels of layer `l` within `r_mm` of `mask` (exact Euclidean distance), plus `mask & cu`
    pub fn disc_grow(&self, mask: &Mask, r_mm: f64, l: usize) -> Mask {
        let cu = &self.cu[l];
        if r_mm <= 0.0 {
            return mask.and(cu);
        }
        if !mask.any() {
            return mask.clone();
        }
        let n = (r_mm / self.p).ceil() as i64 + 1;
        let thr = r_mm + 1e-9;
        // offsets within the distance (sqrt(di^2 + dj^2) * p <= r: scipy edt * p)
        let mut offs: Vec<(i64, i64)> = vec![];
        for di in -n..=n {
            for dj in -n..=n {
                if (((di * di + dj * dj) as f64).sqrt()) * self.p <= thr {
                    offs.push((di, dj));
                }
            }
        }
        let (h, w) = (self.h as i64, self.w as i64);
        let mut out = mask.and(cu);
        // the nearest mask pixel of an outside pixel has a 4-neighbour outside the mask: stamp from those only
        for (i, j) in mask.iter() {
            let (ii, jj) = (i as i64, j as i64);
            let border = [(-1i64, 0i64), (1, 0), (0, -1), (0, 1)].iter().any(|&(a, b)| {
                let (y, x) = (ii + a, jj + b);
                y < 0 || x < 0 || y >= h || x >= w || !mask.get(y as usize, x as usize)
            });
            if !border {
                continue;
            }
            for &(a, b) in &offs {
                let (y, x) = (ii + a, jj + b);
                if y >= 0 && x >= 0 && y < h && x < w && cu.get(y as usize, x as usize) {
                    out.set(y as usize, x as usize, true);
                }
            }
        }
        out
    }

    /// copper pixels of layer `l` within `r_mm` of the point (pixel-centre distance)
    pub fn disc(&self, x: f64, y: f64, r_mm: f64, l: usize) -> Mask {
        let mut m = Mask::new(self.w, self.h);
        let (i, j) = self.ij(x, y);
        let n = (r_mm / self.p).ceil() as i64;
        let (i0, i1) = ((i - n).max(0), (i + n + 1).min(self.h as i64));
        let (j0, j1) = ((j - n).max(0), (j + n + 1).min(self.w as i64));
        let (p2, r2) = (self.p * self.p, r_mm * r_mm);
        for ii in i0..i1 {
            for jj in j0..j1 {
                let d2 = (ii - i) * (ii - i) + (jj - j) * (jj - j);
                if d2 as f64 * p2 <= r2 && self.cu[l].get(ii as usize, jj as usize) {
                    m.set(ii as usize, jj as usize, true);
                }
            }
        }
        m
    }

    /// per layer, the copper of a terminal pad set, grown by `exempt_mm` for pads inside their courtyard
    pub fn terminal_masks(&self, pads: &[&PadDump], exempt_mm: f64) -> Vec<Option<Mask>> {
        (0..self.layers.len())
            .map(|l| {
                let mut acc = Mask::new(self.w, self.h);
                for p in pads {
                    let Some(poly) = p.poly_on(&self.layers[l]) else { continue };
                    let mut m = self.polys(poly);
                    if !m.any() {
                        // a pad below the pixel pitch: its centre pixel
                        let (i, j) = self.ij(p.x, p.y);
                        if i >= 0 && j >= 0 && (i as usize) < self.h && (j as usize) < self.w {
                            m.set(i as usize, j as usize, true);
                        }
                    }
                    let g = if exempt_mm != 0.0 { self.disc_grow(&m, if p.courtyard { exempt_mm } else { 0.0 }, l) } else { m.and(&self.cu[l]) };
                    acc.or_assign(&g);
                }
                acc.any().then_some(acc)
            })
            .collect()
    }
}

/// 8-connected components (scipy `ndimage.label` with a 3x3 structure): label per pixel (0 = background), labels
/// numbered by the raster order of each component's first pixel; returns (labels, count).
pub fn label8(m: &Mask) -> (Vec<u32>, u32) {
    let (w, h) = (m.w, m.h);
    let mut lab = vec![0u32; w * h];
    let mut k = 0u32;
    let mut stack: Vec<usize> = vec![];
    for (i, j) in m.iter() {
        let s = i * w + j;
        if lab[s] != 0 {
            continue;
        }
        k += 1;
        lab[s] = k;
        stack.push(s);
        while let Some(q) = stack.pop() {
            let (qi, qj) = ((q / w) as i64, (q % w) as i64);
            for di in -1..=1i64 {
                for dj in -1..=1i64 {
                    let (y, x) = (qi + di, qj + dj);
                    if y < 0 || x < 0 || y >= h as i64 || x >= w as i64 {
                        continue;
                    }
                    let t = y as usize * w + x as usize;
                    if m.px[t] && lab[t] == 0 {
                        lab[t] = k;
                        stack.push(t);
                    }
                }
            }
        }
    }
    (lab, k)
}

/// `binary_dilation(m, iterations=n)` with the default cross (4-neighbour) structure
pub fn dilate4(m: &Mask, n: usize) -> Mask {
    let mut cur = m.clone();
    for _ in 0..n {
        let mut nx = cur.clone();
        for (i, j) in cur.iter() {
            for (a, b) in [(-1i64, 0i64), (1, 0), (0, -1), (0, 1)] {
                let (y, x) = (i as i64 + a, j as i64 + b);
                if y >= 0 && x >= 0 && (y as usize) < m.h && (x as usize) < m.w {
                    nx.set(y as usize, x as usize, true);
                }
            }
        }
        cur = nx;
    }
    cur
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<[f64; 2]> {
        vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
    }

    #[test]
    fn rectangle_fill_is_inclusive_of_its_integer_corners() {
        // Pillow fills x 2..=5, y 1..=3 for the rectangle (2,1)-(5,3)
        let mut m = Mask::new(8, 6);
        fill_polygon(&mut m, &[(2.0, 1.0), (5.0, 1.0), (5.0, 3.0), (2.0, 3.0)], true);
        assert_eq!(m.count(), 4 * 3);
        assert!(m.get(1, 2) && m.get(3, 5) && !m.get(0, 2) && !m.get(4, 5) && !m.get(2, 6));
        // coordinates are truncated: (2.9, 1.9) behaves as (2, 1)
        let mut m2 = Mask::new(8, 6);
        fill_polygon(&mut m2, &[(2.9, 1.9), (5.9, 1.9), (5.9, 3.9), (2.9, 3.9)], true);
        assert_eq!(m, m2);
    }

    #[test]
    fn rounding_helpers() {
        assert_eq!((round_up(2.5), round_down(2.5), round_up(-2.5), round_down(-2.5)), (3, 2, -3, -2));
        assert_eq!((round_up(2.49), round_down(2.51)), (2, 3));
    }

    #[test]
    fn raster_polys_disc_and_grow() {
        let net = NetDump { copper: vec![("F.Cu".into(), vec![vec![rect(0.0, 0.0, 10.0, 2.0)]])], pads: vec![], vias: vec![] };
        let r = Raster::new(&net, &["F.Cu".into(), "B.Cu".into()], 0.1, 1.0);
        assert_eq!((r.w, r.h), (121, 41));
        assert!(r.cu[0].any() && !r.cu[1].any());
        let n = r.cu[0].count();
        assert!((100 * 20..=102 * 22).contains(&n), "{n}");
        let d = r.disc(5.0, 1.0, 0.5, 0);
        // d^2 p^2 <= r^2 in floating point, as the reference: 25 * 0.1^2 = 0.25000000000000006 > 0.25, so the 12
        // pixels at exactly 5 px are out (69 of 81) ...
        assert_eq!(d.count(), 69, "pixels within 5 px of the centre");
        let mut seed = Mask::new(r.w, r.h);
        let (i, j) = r.ij(5.0, 1.0);
        seed.set(i as usize, j as usize, true);
        // ... while the distance-transform growth (sqrt(25) * 0.1 <= 0.5 + 1e-9) keeps them
        let g = r.disc_grow(&seed, 0.5, 0);
        assert_eq!(g.count(), 81);
        assert!(d.iter().all(|(i, j)| g.get(i, j)));
        assert_eq!(r.disc_grow(&seed, 0.0, 0).count(), 1);
        let (lab, k) = label8(&r.cu[0]);
        assert_eq!(k, 1);
        assert_eq!(lab.iter().filter(|&&x| x == 1).count(), n);
        assert_eq!(dilate4(&seed, 2).count(), 13);
    }

    #[test]
    fn dump_parser_is_exact() {
        // 98.27499999999999 is mis-parsed by 1 ulp by serde_json's default (non float_roundtrip) parser on some inputs;
        // the dump parser must equal Rust's correctly rounded parse for every number
        let txt = r#"{"layers": ["F.Cu"], "nets": {"+V": {"copper": {"F.Cu": [[[[98.27499999999999, 1e-3], [0.1, -2.5E2], [3, 4]]]]}, "pads": [], "vias": [{"x": 1.0000000000000002, "y": 0, "drill": 0.3, "layers": [], "pad": {"F.Cu": 0.6}}]}}}"#;
        let d = Dump::parse(txt).unwrap();
        let ring = &d.nets["+V"].copper[0].1[0][0];
        assert_eq!(ring[0], ["98.27499999999999".parse::<f64>().unwrap(), 1e-3]);
        assert_eq!(ring[1], [0.1, -250.0]);
        assert_eq!(d.nets["+V"].vias[0].x, 1.0000000000000002);
        assert!(Dump::parse("{\"layers\": [}").is_err());
        // deep nesting is an error, not a stack overflow
        let deep = format!("{{\"layers\": {}{}, \"nets\": {{}}}}", "[".repeat(100_000), "]".repeat(100_000));
        assert!(Dump::parse(&deep).unwrap_err().to_string().contains("nested too deep"));
    }

    #[test]
    fn ties_round_to_even_like_python() {
        let net = NetDump { copper: vec![("F.Cu".into(), vec![vec![rect(0.0, 0.0, 1.0, 1.0)]])], pads: vec![], vias: vec![] };
        let r = Raster::new(&net, &["F.Cu".into()], 1.0, 0.0);
        assert_eq!(r.ij(0.5, 1.5), (2, 0));
        assert_eq!(r.ij(2.5, 3.5), (4, 2));
    }
}
