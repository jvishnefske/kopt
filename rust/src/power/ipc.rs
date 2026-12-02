//! IPC-2221 conductor sizing (Fig. 6-4 curve fit): `I = k * dT^0.44 * A^0.725`, `A = W[mil] * t[mil]`, `k = 0.048`
//! for outer layers and `0.024` for inner ones. Port of `power_copper.py` (`ipc_current`, `ipc_dT`, `via_amp`) and
//! `b2/dru.py` (`width`).
use crate::config::{Config, PowerCfg, StackupCfg};

pub const MIL: f64 = 0.0254;
pub const K_OUTER: f64 = 0.048;
pub const K_INNER: f64 = 0.024;

/// Copper thickness of the outer and inner layers, in mil (rounded to 1/1000 mil as the IPC charts and the reference
/// scripts quote them: 1 oz = 1.378 mil, 0.5 oz = 0.689 mil).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stackup {
    pub outer_mil: f64,
    pub inner_mil: f64,
}

impl Stackup {
    pub fn from_mm(outer_mm: f64, inner_mm: f64) -> Stackup {
        let r = |mm: f64| (mm / MIL * 1000.0).round() / 1000.0;
        Stackup { outer_mil: r(outer_mm), inner_mil: r(inner_mm) }
    }
    /// The stackup of a config (`preset`: a CLI `--stackup` override).
    pub fn of(cfg: &StackupCfg, preset: Option<&str>) -> anyhow::Result<Stackup> {
        let (o, i) = cfg.resolve(preset)?;
        Ok(Stackup::from_mm(o, i))
    }
    pub fn jlc6() -> Stackup {
        Stackup::from_mm(0.035, 0.0175)
    }
    /// (k, t mil) of a layer class
    pub fn kt(&self, outer: bool) -> (f64, f64) {
        if outer {
            (K_OUTER, self.outer_mil)
        } else {
            (K_INNER, self.inner_mil)
        }
    }
    /// current-equivalent weight of an inner layer per mm of width relative to an outer one: at equal dT an inner
    /// conductor of area A carries what an outer one of area A * (k_in/k_out)^(1/0.725) carries
    pub fn inner_weight(&self) -> f64 {
        (K_INNER / K_OUTER).powf(1.0 / 0.725) * self.inner_mil / self.outer_mil
    }

    /// Current a conductor of `width_mm` carries at `dt` °C rise.
    pub fn current(&self, width_mm: f64, outer: bool, dt: f64) -> f64 {
        if width_mm <= 0.0 {
            return 0.0;
        }
        let (k, t) = self.kt(outer);
        k * dt.powf(0.44) * (width_mm / MIL * t).powf(0.725)
    }

    /// Current of parallel conductors `(width_mm, outer)` at `dt`.
    pub fn current_parallel(&self, widths: &[(f64, bool)], dt: f64) -> f64 {
        widths.iter().map(|&(w, o)| self.current(w, o, dt)).sum()
    }

    /// Temperature rise of parallel conductors carrying `current` in total: `sum_i k_i dT^.44 A_i^.725 = I`.
    pub fn dt_parallel(&self, current: f64, widths: &[(f64, bool)]) -> f64 {
        let s = self.current_parallel(widths, 1.0);
        if s <= 0.0 {
            return f64::INFINITY;
        }
        (current / s).powf(1.0 / 0.44)
    }

    /// Minimum width (mm) for `current` at `dt`, unrounded.
    pub fn width_exact(&self, current: f64, outer: bool, dt: f64) -> f64 {
        let (k, t) = self.kt(outer);
        let a = (current / (k * dt.powf(0.44))).powf(1.0 / 0.725);
        a / t * MIL
    }

    /// Rule width (mm): rounded up to 0.01 mm, never below `min_width` (port of b2/dru.py `width`).
    pub fn rule_width(&self, current: f64, outer: bool, dt: f64, min_width: f64) -> f64 {
        let w = self.width_exact(current, outer, dt);
        min_width.max(((w * 100.0) - 1e-9).ceil() / 100.0)
    }
}

/// IPC-2221 external-conductor ampacity of a via barrel of `drill_mm` with `plating` mm copper at `dt` (viaflow.py).
pub fn via_amp(drill_mm: f64, plating: f64, dt: f64) -> f64 {
    let r = drill_mm / 2.0;
    let a = std::f64::consts::PI * ((r + plating).powi(2) - r * r) / (MIL * MIL);
    K_OUTER * dt.powf(0.44) * a.powf(0.725)
}

/// The stackup and power defaults of a config.
pub fn of_config(cfg: &Config, preset: Option<&str>) -> anyhow::Result<(Stackup, PowerCfg)> {
    Ok((Stackup::of(&cfg.stackup, preset)?, cfg.power.clone()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn jlc6_rule_widths_match_the_rex_dru_header() {
        // rex.kicad_dru POWER RULES "Resulting minimum widths (outer 1 oz / inner 0.5 oz)" (b2/dru.py)
        let s = Stackup::jlc6();
        assert_eq!((s.outer_mil, s.inner_mil), (1.378, 0.689));
        for (i, o, n) in [(5.8, 3.40, 17.66), (5.0, 2.77, 14.39), (3.0, 1.37, 7.12), (2.5, 1.07, 5.54), (2.0, 0.79, 4.07), (1.0, 0.31, 1.57), (0.6, 0.15, 0.78), (0.5, 0.12, 0.61), (0.3, 0.06, 0.30), (0.1, 0.05, 0.07)] {
            assert!((s.rule_width(i, true, 10.0, 0.05) - o).abs() < 1e-9, "{i} A outer");
            assert!((s.rule_width(i, false, 10.0, 0.05) - n).abs() < 1e-9, "{i} A inner");
        }
    }

    #[test]
    fn current_width_round_trip_and_parallel_dt() {
        let s = Stackup::jlc6();
        let w = s.width_exact(3.0, true, 10.0);
        assert!((s.current(w, true, 10.0) - 3.0).abs() < 1e-9);
        // one conductor: dT at its own rated current is the design dT
        assert!((s.dt_parallel(3.0, &[(w, true)]) - 10.0).abs() < 1e-9);
        // two equal conductors in parallel carry twice the current at the same dT
        assert!((s.dt_parallel(6.0, &[(w, true), (w, true)]) - 10.0).abs() < 1e-9);
        assert!(s.dt_parallel(1.0, &[]).is_infinite());
        // inner weight (power_copper.py INNER_WEIGHT = 0.19)
        assert!((s.inner_weight() - 0.1925).abs() < 1e-3, "{}", s.inner_weight());
        // an inner conductor of width w / inner_weight carries what an outer one of width w does
        let wi = w / s.inner_weight();
        assert!((s.current(wi, false, 10.0) - 3.0).abs() < 1e-6);
    }

    #[test]
    fn via_ampacity_matches_viaflow_table() {
        // viaflow.py docstring: 0.15 / 0.2 / 0.25 / 0.3 / 0.635 mm drill = 1.21 / 1.46 / 1.69 / 1.90 / 3.18 A
        for (d, a) in [(0.15, 1.21), (0.2, 1.46), (0.25, 1.69), (0.3, 1.90), (0.635, 3.18)] {
            assert!((via_amp(d, 0.025, 10.0) - a).abs() < 0.006, "{d}: {}", via_amp(d, 0.025, 10.0));
        }
    }
}
