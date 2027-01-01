//! Negotiated-congestion (PathFinder) grid search (port of kopt/route/pathfinder.py).
//!
//! State = (layer, y, x), flat (l*ny + y)*nx + x. Moves: 8 in-plane neighbours (45 deg diagonals cost sqrt 2,
//! no corner cutting) and via moves l -> l+-1 at the same (y, x).
//!   cost(cell) = step * (1 + hist) * dir_penalty + bend + pres * pressT
//!   cost(via)  = (via_cost + pres * pressV) * (1 + hist)

use std::cmp::Ordering;
use std::collections::BinaryHeap;

pub const SQ2: f64 = std::f64::consts::SQRT_2;
const DY: [i64; 8] = [0, 0, 1, -1, 1, 1, -1, -1];
const DX: [i64; 8] = [1, -1, 0, 0, 1, -1, 1, -1];

#[derive(Copy, Clone, PartialEq)]
struct Node(f64, usize);
impl Eq for Node {}
impl Ord for Node {
    fn cmp(&self, o: &Self) -> Ordering {
        o.0.partial_cmp(&self.0).unwrap_or(Ordering::Equal).then_with(|| o.1.cmp(&self.1))
    }
}
impl PartialOrd for Node {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}

pub type Kernel = Vec<(i64, i64)>;

/// All mutable router state (occupancy, pressure, history, A* scratch).
pub struct State {
    pub l: usize,
    pub ny: usize,
    pub nx: usize,
    pub occ_t: Vec<i32>,
    pub occ_v: Vec<i32>,
    pub press_t: Vec<i32>,
    pub press_v: Vec<i32>,
    /// occupancy of wide copper only (class-width track cells, class-size vias): what a narrow cell / region via
    /// must also keep the global distance from
    pub occ_tw: Vec<i32>,
    pub occ_vw: Vec<i32>,
    /// extra pressure seen only by a wide searcher: narrow copper within the global kernel but outside its own
    pub press_xt: Vec<i32>,
    pub press_xv: Vec<i32>,
    pub own_t: Vec<i32>,
    pub own_v: Vec<i32>,
    pub own_vtmp: Vec<i32>,
    pub hist: Vec<f32>,
    dist: Vec<f64>,
    prev: Vec<i64>,
    pub tgt: Vec<u8>,
    vis: Vec<usize>,
    /// the last search stopped at its deadline (its empty result is not "no path")
    pub aborted: bool,
    /// expansions not yet charged to the meter (`Params::meter`), < 1024
    pub meter_carry: u64,
}

pub struct Params<'a> {
    pub pres: f64,
    pub via_cost: f64,
    pub dirs: &'a [u8],
    pub dirpen: f64,
    pub bendpen: f64,
    pub k_hh: &'a Kernel,
    pub hh_back: usize,
    /// the searching net's narrow track cells / region-via cells (empty: every cell is wide)
    pub narrow: &'a [u8],
    pub rvia: &'a [u8],
    /// give up (no path, `State::aborted` set) once this instant has passed; checked every 4096 expansions
    pub deadline: Option<std::time::Instant>,
    /// other nets' committed copper is a wall, not a cost: a cell (or via) inside their conflict kernels is not
    /// entered, except the target cells (the net's own terminals). The completion pass of the legalizer
    pub hard: bool,
    /// work-unit meter (zoo budget): every node expansion costs one unit, charged in chunks of 1024; when it
    /// refuses, the search stops as at the deadline (`State::aborted`). None = no metering (the CLI default)
    pub meter: Option<&'a crate::zoo::budget::Budget>,
    /// layers (grid index) the searching net may put tracks on; empty: every layer. A cell on another layer is
    /// only passed through by a via (`RouteOpts::net_layers`)
    pub layers: &'a [bool],
}

/// Conflict kernels of one net: the global (worst class pair) set, and the region set for its narrow track cells
/// (`narrow[flat cell] != 0`) and its region-size vias (`rvia[plane cell] != 0`). A pair with one wide member is
/// found from the wide member's side with the global kernels.
pub struct KSel<'a> {
    pub kt: &'a Kernel,
    pub kvt: &'a Kernel,
    pub kvv: &'a Kernel,
    pub r: Option<(&'a Kernel, &'a Kernel, &'a Kernel)>,
    /// global kernel minus region kernel (the ring where only a wide partner conflicts)
    pub d: Option<(&'a Kernel, &'a Kernel, &'a Kernel)>,
    pub narrow: &'a [u8],
    pub rvia: &'a [u8],
}

impl<'a> KSel<'a> {
    pub fn plain(kt: &'a Kernel, kvt: &'a Kernel, kvv: &'a Kernel) -> KSel<'a> {
        KSel { kt, kvt, kvv, r: None, d: None, narrow: &[], rvia: &[] }
    }
    /// (track-track, track-via) kernels of a track cell
    #[inline]
    pub fn of_track(&self, f: usize) -> (&'a Kernel, &'a Kernel) {
        match self.r {
            Some(r) if !self.narrow.is_empty() && self.narrow[f] != 0 => (r.0, r.1),
            _ => (self.kt, self.kvt),
        }
    }
    #[inline]
    pub fn is_narrow(&self, f: usize) -> bool {
        self.r.is_some() && !self.narrow.is_empty() && self.narrow[f] != 0
    }
    #[inline]
    pub fn is_rvia(&self, c: usize) -> bool {
        self.r.is_some() && !self.rvia.is_empty() && self.rvia[c] != 0
    }
    /// (via-track, via-via) kernels of a via at a plane cell
    #[inline]
    pub fn of_via(&self, c: usize) -> (&'a Kernel, &'a Kernel) {
        match self.r {
            Some(r) if !self.rvia.is_empty() && self.rvia[c] != 0 => (r.1, r.2),
            _ => (self.kvt, self.kvv),
        }
    }
}

#[inline]
fn usable(m: i32, ni: i32) -> bool {
    m == -1 || m == ni
}

impl State {
    pub fn new(l: usize, ny: usize, nx: usize) -> State {
        let n = l * ny * nx;
        State {
            l,
            ny,
            nx,
            occ_t: vec![0; n],
            occ_v: vec![0; ny * nx],
            press_t: vec![0; n],
            press_v: vec![0; ny * nx],
            occ_tw: vec![0; n],
            occ_vw: vec![0; ny * nx],
            press_xt: vec![0; n],
            press_xv: vec![0; ny * nx],
            own_t: vec![0; n],
            own_v: vec![0; ny * nx],
            own_vtmp: vec![0; ny * nx],
            hist: vec![0.0; n],
            dist: vec![f64::INFINITY; n],
            prev: vec![-1; n],
            tgt: vec![0; n],
            vis: Vec::with_capacity(1 << 16),
            aborted: false,
            meter_carry: 0,
        }
    }

    #[inline]
    fn inb(&self, y: i64, x: i64) -> bool {
        y >= 0 && x >= 0 && (y as usize) < self.ny && (x as usize) < self.nx
    }

    fn hh_ok(&self, y: usize, x: usize, u: usize, p: &Params) -> bool {
        let (ny, nx) = (self.ny, self.nx);
        for &(dy, dx) in p.k_hh.iter() {
            if dy == 0 && dx == 0 {
                continue;
            }
            let (yy, xx) = (y as i64 + dy, x as i64 + dx);
            if self.inb(yy, xx) && self.own_vtmp[yy as usize * nx + xx as usize] > 0 {
                return false;
            }
        }
        let mut c = u;
        for _ in 0..p.hh_back {
            let pc = self.prev[c];
            if pc < 0 {
                break;
            }
            let pc = pc as usize;
            let (ct, pt) = (c / nx, pc / nx);
            if ct / ny != pt / ny {
                let (py, px) = ((pt % ny) as i64, (pc % nx) as i64);
                if !(py == y as i64 && px == x as i64) && p.k_hh.contains(&(py - y as i64, px - x as i64)) {
                    return false;
                }
            }
            c = pc;
        }
        true
    }

    /// A* from all src cells to the first cell with tgt set. win = [y0,y1,x0,x1] search window, tb = target bbox.
    /// Returns (path source-first, window_touched).
    #[allow(clippy::too_many_arguments)]
    pub fn search(&mut self, mask: &[i32], vmask: &[i32], ni: i32, src: &[usize], win: [i64; 4], tb: [i64; 4], p: &Params) -> (Vec<usize>, bool) {
        let (l_n, ny, nx) = (self.l, self.ny, self.nx);
        let [y0, y1, x0, x1] = win;
        let [ty0, ty1, tx0, tx1] = tb;
        let heur = |y: i64, x: i64| {
            let hx = (tx0 - x).max(0).max(x - tx1) as f64;
            let hy = (ty0 - y).max(0).max(y - ty1) as f64;
            hx.max(hy) + (SQ2 - 1.0) * hx.min(hy)
        };
        let mut heap = BinaryHeap::new();
        self.vis.clear();
        for &s in src {
            if self.dist[s] != 0.0 {
                self.dist[s] = 0.0;
                self.prev[s] = -1;
                self.vis.push(s);
                heap.push(Node(0.0, s));
            }
        }
        let mut found: i64 = -1;
        let mut touched = false;
        let mut pops: u32 = 0;
        self.aborted = false;
        if p.meter.map(|m| m.exhausted()).unwrap_or(false) {
            // the budget is spent: no new search starts (callers treat it as the deadline)
            heap.clear();
            self.aborted = true;
        }
        while let Some(Node(f, u)) = heap.pop() {
            pops = pops.wrapping_add(1);
            if let Some(m) = p.meter {
                // charged in chunks of 1024 expansions, carried over from search to search
                self.meter_carry += 1;
                if self.meter_carry >= 0x400 {
                    self.meter_carry -= 0x400;
                    if !m.spend(0x400) {
                        self.aborted = true;
                        touched = false;
                        break;
                    }
                }
            }
            if pops & 0xfff == 0 {
                if let Some(dl) = p.deadline {
                    if std::time::Instant::now() >= dl {
                        self.aborted = true;
                        touched = false;
                        break;
                    }
                }
            }
            let x = (u % nx) as i64;
            let t = u / nx;
            let y = (t % ny) as i64;
            let l = t / ny;
            let du = self.dist[u];
            let h = heur(y, x);
            if f > du + h + 1e-9 {
                continue;
            }
            if self.tgt[u] != 0 {
                found = u as i64;
                break;
            }
            let pu = self.prev[u];
            let (mut iny, mut inx) = (9i64, 9i64);
            if pu >= 0 {
                let pu = pu as usize;
                let pt = pu / nx;
                if pt / ny == l {
                    iny = y - (pt % ny) as i64;
                    inx = x - (pu % nx) as i64;
                }
            }
            let planar = p.layers.is_empty() || p.layers[l];
            for k in 0..8 {
                if !planar {
                    break;
                }
                let (yy, xx) = (y + DY[k], x + DX[k]);
                if yy < y0 || yy > y1 || xx < x0 || xx > x1 {
                    if self.inb(yy, xx) {
                        touched = true;
                    }
                    continue;
                }
                let base = l * ny * nx;
                let v = base + yy as usize * nx + xx as usize;
                if !usable(mask[v], ni) {
                    continue;
                }
                let diag = k >= 4;
                if diag && (!usable(mask[base + yy as usize * nx + x as usize], ni) || !usable(mask[base + y as usize * nx + xx as usize], ni)) {
                    continue;
                }
                let step = if diag { SQ2 } else { 1.0 };
                let mut pen = 1.0;
                match p.dirs[l] {
                    1 => {
                        if DX[k] == 0 {
                            pen = 1.0 + p.dirpen
                        } else if diag {
                            pen = 1.0 + 0.5 * p.dirpen
                        }
                    }
                    2 => {
                        if DY[k] == 0 {
                            pen = 1.0 + p.dirpen
                        } else if diag {
                            pen = 1.0 + 0.5 * p.dirpen
                        }
                    }
                    _ => {}
                }
                let bp = if iny != 9 && (iny != DY[k] || inx != DX[k]) { p.bendpen } else { 0.0 };
                let px = if p.narrow.is_empty() || p.narrow[v] == 0 { self.press_xt[v] } else { 0 };
                if p.hard && self.press_t[v] + px > 0 && self.tgt[v] == 0 {
                    continue;
                }
                let c = du + bp + step * (1.0 + self.hist[v] as f64) * pen + p.pres * (self.press_t[v] + px) as f64;
                if c < self.dist[v] - 1e-12 {
                    if self.dist[v] == f64::INFINITY {
                        self.vis.push(v);
                    }
                    self.dist[v] = c;
                    self.prev[v] = u as i64;
                    heap.push(Node(c + heur(yy, xx), v));
                }
            }
            let cell = y as usize * nx + x as usize;
            let via_free = !p.hard || self.press_v[cell] + (if p.rvia.is_empty() || p.rvia[cell] == 0 { self.press_xv[cell] } else { 0 }) == 0;
            if l_n > 1 && via_free && usable(vmask[cell], ni) && self.hh_ok(y as usize, x as usize, u, p) {
                let mut vc = -1.0;
                for dl in [-1i64, 1] {
                    let ll = l as i64 + dl;
                    if ll < 0 || ll >= l_n as i64 {
                        continue;
                    }
                    let v = ll as usize * ny * nx + cell;
                    if !usable(mask[v], ni) {
                        continue;
                    }
                    if p.hard && self.tgt[v] == 0 && self.press_t[v] + (if p.narrow.is_empty() || p.narrow[v] == 0 { self.press_xt[v] } else { 0 }) > 0 {
                        continue;
                    }
                    if vc < 0.0 {
                        let px = if p.rvia.is_empty() || p.rvia[cell] == 0 { self.press_xv[cell] } else { 0 };
                        vc = p.via_cost + p.pres * (self.press_v[cell] + px) as f64;
                    }
                    let c = du + vc * (1.0 + self.hist[v] as f64);
                    if c < self.dist[v] - 1e-12 {
                        if self.dist[v] == f64::INFINITY {
                            self.vis.push(v);
                        }
                        self.dist[v] = c;
                        self.prev[v] = u as i64;
                        heap.push(Node(c + h, v));
                    }
                }
            }
        }
        let mut path = vec![];
        if found >= 0 {
            let mut u = found;
            while u >= 0 {
                path.push(u as usize);
                u = self.prev[u as usize];
            }
            path.reverse();
        }
        for &v in &self.vis {
            self.dist[v] = f64::INFINITY;
            self.prev[v] = -1;
        }
        (path, touched)
    }

    pub fn add_net(&mut self, cells: &[usize], vias: &[usize], ks: &KSel, sign: i32) {
        for &f in cells {
            self.occ_t[f] += sign;
            if !ks.is_narrow(f) {
                self.occ_tw[f] += sign;
            }
        }
        for &f in vias {
            self.occ_v[f] += sign;
            if !ks.is_rvia(f) {
                self.occ_vw[f] += sign;
            }
        }
    }

    /// pressT = other nets' track cells inside kT + vias inside kVT; pressV = tracks in kVT (any layer) + vias in kVV.
    pub fn add_press(&mut self, cells: &[usize], vias: &[usize], ks: &KSel, sign: i32) {
        let (l_n, ny, nx) = (self.l, self.ny, self.nx);
        for &f in cells {
            let (kt, kvt) = ks.of_track(f);
            let x = (f % nx) as i64;
            let t = f / nx;
            let (y, l) = ((t % ny) as i64, t / ny);
            for &(dy, dx) in kt {
                let (yy, xx) = (y + dy, x + dx);
                if self.inb(yy, xx) {
                    self.press_t[(l * ny + yy as usize) * nx + xx as usize] += sign;
                }
            }
            for &(dy, dx) in kvt {
                let (yy, xx) = (y + dy, x + dx);
                if self.inb(yy, xx) {
                    self.press_v[yy as usize * nx + xx as usize] += sign;
                }
            }
            if let (true, Some(d)) = (ks.is_narrow(f), ks.d) {
                for &(dy, dx) in d.0 {
                    let (yy, xx) = (y + dy, x + dx);
                    if self.inb(yy, xx) {
                        self.press_xt[(l * ny + yy as usize) * nx + xx as usize] += sign;
                    }
                }
                for &(dy, dx) in d.1 {
                    let (yy, xx) = (y + dy, x + dx);
                    if self.inb(yy, xx) {
                        self.press_xv[yy as usize * nx + xx as usize] += sign;
                    }
                }
            }
        }
        for &f in vias {
            if let (true, Some(d)) = (ks.is_rvia(f), ks.d) {
                let (y, x) = ((f / nx) as i64, (f % nx) as i64);
                for &(dy, dx) in d.1 {
                    let (yy, xx) = (y + dy, x + dx);
                    if self.inb(yy, xx) {
                        for l in 0..l_n {
                            self.press_xt[(l * ny + yy as usize) * nx + xx as usize] += sign;
                        }
                    }
                }
                for &(dy, dx) in d.2 {
                    let (yy, xx) = (y + dy, x + dx);
                    if self.inb(yy, xx) {
                        self.press_xv[yy as usize * nx + xx as usize] += sign;
                    }
                }
            }
            let (kvt, kvv) = ks.of_via(f);
            let (y, x) = ((f / nx) as i64, (f % nx) as i64);
            for &(dy, dx) in kvt {
                let (yy, xx) = (y + dy, x + dx);
                if self.inb(yy, xx) {
                    for l in 0..l_n {
                        self.press_t[(l * ny + yy as usize) * nx + xx as usize] += sign;
                    }
                }
            }
            for &(dy, dx) in kvv {
                let (yy, xx) = (y + dy, x + dx);
                if self.inb(yy, xx) {
                    self.press_v[yy as usize * nx + xx as usize] += sign;
                }
            }
        }
    }

    /// Per-cell / per-via conflict counts of one net against all others.
    pub fn net_conflicts(&mut self, cells: &[usize], vias: &[usize], ks: &KSel) -> (Vec<i64>, Vec<i64>) {
        let (l_n, ny, nx) = (self.l, self.ny, self.nx);
        for &f in cells {
            self.own_t[f] += 1;
        }
        for &f in vias {
            self.own_v[f] += 1;
        }
        let mut cc = vec![0i64; cells.len()];
        for (i, &f) in cells.iter().enumerate() {
            let (kt, kvt) = ks.of_track(f);
            let x = (f % nx) as i64;
            let t = f / nx;
            let (y, l) = ((t % ny) as i64, t / ny);
            let mut c = 0i64;
            for &(dy, dx) in kt {
                let (yy, xx) = (y + dy, x + dx);
                if self.inb(yy, xx) {
                    let g = (l * ny + yy as usize) * nx + xx as usize;
                    c += (self.occ_t[g] - self.own_t[g]) as i64;
                }
            }
            for &(dy, dx) in kvt {
                let (yy, xx) = (y + dy, x + dx);
                if self.inb(yy, xx) {
                    let g = yy as usize * nx + xx as usize;
                    c += (self.occ_v[g] - self.own_v[g]) as i64;
                }
            }
            if let (true, Some(d)) = (ks.is_narrow(f), ks.d) {
                // wide copper of other nets in the ring between the region and the global kernel
                for &(dy, dx) in d.0 {
                    let (yy, xx) = (y + dy, x + dx);
                    if self.inb(yy, xx) {
                        let g = (l * ny + yy as usize) * nx + xx as usize;
                        c += (self.occ_tw[g] - if ks.is_narrow(g) { 0 } else { self.own_t[g] }) as i64;
                    }
                }
                for &(dy, dx) in d.1 {
                    let (yy, xx) = (y + dy, x + dx);
                    if self.inb(yy, xx) {
                        let g = yy as usize * nx + xx as usize;
                        c += (self.occ_vw[g] - if ks.is_rvia(g) { 0 } else { self.own_v[g] }) as i64;
                    }
                }
            }
            cc[i] = c;
        }
        let mut vc = vec![0i64; vias.len()];
        for (i, &f) in vias.iter().enumerate() {
            let (kvt, kvv) = ks.of_via(f);
            let (y, x) = ((f / nx) as i64, (f % nx) as i64);
            let mut c = 0i64;
            for &(dy, dx) in kvt {
                let (yy, xx) = (y + dy, x + dx);
                if self.inb(yy, xx) {
                    for l in 0..l_n {
                        let g = (l * ny + yy as usize) * nx + xx as usize;
                        c += (self.occ_t[g] - self.own_t[g]) as i64;
                    }
                }
            }
            for &(dy, dx) in kvv {
                let (yy, xx) = (y + dy, x + dx);
                if self.inb(yy, xx) {
                    let g = yy as usize * nx + xx as usize;
                    c += (self.occ_v[g] - self.own_v[g]) as i64;
                }
            }
            if let (true, Some(d)) = (ks.is_rvia(f), ks.d) {
                for &(dy, dx) in d.1 {
                    let (yy, xx) = (y + dy, x + dx);
                    if self.inb(yy, xx) {
                        for l in 0..l_n {
                            let g = (l * ny + yy as usize) * nx + xx as usize;
                            c += (self.occ_tw[g] - if ks.is_narrow(g) { 0 } else { self.own_t[g] }) as i64;
                        }
                    }
                }
                for &(dy, dx) in d.2 {
                    let (yy, xx) = (y + dy, x + dx);
                    if self.inb(yy, xx) {
                        let g = yy as usize * nx + xx as usize;
                        c += (self.occ_vw[g] - if ks.is_rvia(g) { 0 } else { self.own_v[g] }) as i64;
                    }
                }
            }
            vc[i] = c;
        }
        for &f in cells {
            self.own_t[f] -= 1;
        }
        for &f in vias {
            self.own_v[f] -= 1;
        }
        (cc, vc)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn search_stops_at_its_deadline() {
        // an open 1x600x600 grid, the target in the far corner: the search needs about 360000 expansions; with a
        // deadline already in the past it gives up at the first check and says so
        let (l, ny, nx) = (1, 600, 600);
        let mut st = State::new(l, ny, nx);
        let mask = vec![-1i32; l * ny * nx];
        let vmask = vec![-1i32; ny * nx];
        st.tgt[ny * nx - 1] = 1;
        let kh = vec![];
        let past = std::time::Instant::now();
        let p = Params { pres: 0.0, via_cost: 10.0, dirs: &[0], dirpen: 0.0, bendpen: 0.0, k_hh: &kh, hh_back: 0, narrow: &[], rvia: &[], deadline: Some(past), hard: false, meter: None, layers: &[] };
        // a heuristic that cannot guide (target box = whole grid) makes it a flood
        let (path, touched) = st.search(&mask, &vmask, 0, &[0], [0, 599, 0, 599], [0, 599, 0, 599], &p);
        assert!(path.is_empty() && !touched && st.aborted);
        assert!(st.dist.iter().all(|d| d.is_infinite()), "scratch arrays must be reset after an abort");
        // without the deadline the same search finds the corner, and the flag is cleared
        let p2 = Params { deadline: None, ..p };
        let (path, _) = st.search(&mask, &vmask, 0, &[0], [0, 599, 0, 599], [0, 599, 0, 599], &p2);
        assert_eq!(*path.last().unwrap(), ny * nx - 1);
        assert!(!st.aborted);
    }

    #[test]
    fn finds_straight_and_detour() {
        let (l, ny, nx) = (1, 5, 9);
        let mut st = State::new(l, ny, nx);
        let mut mask = vec![-1i32; l * ny * nx];
        // wall at x=4 except y=4
        for y in 0..4 {
            mask[y * nx + 4] = -2;
        }
        let vmask = vec![-1i32; ny * nx];
        let src = [2 * nx];
        st.tgt[2 * nx + 8] = 1;
        let kh = vec![];
        let p = Params { pres: 0.0, via_cost: 10.0, dirs: &[0], dirpen: 0.0, bendpen: 0.0, k_hh: &kh, hh_back: 0, narrow: &[], rvia: &[], deadline: None, hard: false, meter: None, layers: &[] };
        let (path, _) = st.search(&mask, &vmask, 0, &src, [0, 4, 0, 8], [2, 2, 8, 8], &p);
        assert_eq!(*path.first().unwrap(), 2 * nx);
        assert_eq!(*path.last().unwrap(), 2 * nx + 8);
        assert!(path.iter().any(|&f| f / nx == 4 && f % nx == 4), "must pass the gap: {:?}", path);
        // scratch arrays reset
        assert!(st.dist.iter().all(|d| d.is_infinite()));
    }
}
