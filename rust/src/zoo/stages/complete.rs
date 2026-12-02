//! `complete` (Post): the completion pass as a stage of its own. The signal nets that still miss connections are
//! routed once more with everything else on the board as fixed copper (walls), with the incumbent's router
//! settings, `--partial` (connections that fit are kept) and `--complete` (nets the conflict legalizer drops are
//! retried around the kept ones). Existing copper is kept (`--rip none`): the pass only adds.

use crate::route::general::RouteOpts;
use crate::zoo::algos::pathfinder_v1::{incumbent_opts, route_board, RANK};
use crate::zoo::registry::Registry;
use crate::zoo::{derive, score, Board, Ctx, Kind, Stage};

pub struct Complete {
    pub opts: RouteOpts,
}

impl Default for Complete {
    fn default() -> Self {
        Complete { opts: RouteOpts { rip: "none".into(), iterations: 10, ..incumbent_opts() } }
    }
}

pub fn register(r: &mut Registry) {
    r.stage(Complete::default(), "route the still incomplete signal nets around all other copper (completion pass)");
}

impl Stage for Complete {
    fn name(&self) -> &str {
        "complete"
    }
    fn kind(&self) -> Kind {
        Kind::Post
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let open = score::fast(b, ctx);
        let sel: Vec<String> = derive::signal_nets(b.model()).into_iter().filter(|n| open.per_net.contains_key(n)).collect();
        if sel.is_empty() {
            return Ok(b.clone());
        }
        route_board(b, ctx, &self.opts, None, Some(sel), RANK, "complete")
    }
}
