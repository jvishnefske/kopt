//! IR: the router's half-pitch 3D grid with exact rasterised masks (`route::grid::Grid`) for a set of nets on a
//! set of routing layers, built on the `Obstacles` IR (all existing copper kept). Through vias are blocked on a
//! board whose rules do not allow them (as `Router::new`).
//!
//! Masks: `g.mask[class][(l * ny + y) * nx + x]` is `FREE` (-1), the index of the one net that may use the cell
//! (its own copper), or `BLOCK` (-2); `g.vmask[class][y * nx + x]` the same for a through via. `g.cls_of[net]` is
//! the net's class; `g.kernels(rules)` the exclusion kernels between new copper of two nets.

use crate::obstacles::Obstacles;
use crate::route::grid::{Grid, BLOCK};
use crate::zoo::ir::obstacles::ObsParams;
use crate::zoo::{Board, Ctx, Ir};

#[derive(Clone, Debug, PartialEq)]
pub struct GridParams {
    /// nets the grid is built for (their own copper is usable by them)
    pub nets: Vec<String>,
    /// routing layers, top to bottom
    pub layers: Vec<String>,
    /// grid pitch in mm; None = the router's default (half of the smallest width + clearance)
    pub pitch: Option<f64>,
    pub obs: ObsParams,
}

impl Ir for Grid {
    type Params = GridParams;
    fn build(b: &Board, ctx: &Ctx, p: &GridParams) -> Grid {
        let rules = ctx.rules(b);
        let obs = ctx.ir::<Obstacles>(b, &p.obs);
        let mut g = Grid::new(b.model().outline_bbox, &rules, &obs, &p.nets, &p.layers, p.pitch);
        if !rules.via_type_ok("through") {
            for vm in g.vmask.iter_mut() {
                vm.iter_mut().for_each(|v| *v = BLOCK);
            }
        }
        g
    }
}
