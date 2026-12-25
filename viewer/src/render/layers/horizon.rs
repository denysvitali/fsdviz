//! DHM25/200 © swisstopo. Same resampled grid and ray sampling as horizon.ts.
use crate::analysis::route::Fix;
use std::f64::consts::{PI, TAU};

const WIDTH: usize = 896;
const HEIGHT: usize = 560;
static GRID: &[u8; WIDTH * HEIGHT] = include_bytes!("../../../../assets/landscape/dhm.bin");

fn elevation(x: f64, y: f64) -> Option<f64> {
    if !(0.0..(WIDTH - 1) as f64).contains(&x) || !(0.0..(HEIGHT - 1) as f64).contains(&y) {
        return None;
    }
    let i = y as usize * WIDTH + x as usize;
    let values = [GRID[i], GRID[i + 1], GRID[i + WIDTH], GRID[i + WIDTH + 1]];
    if values.contains(&0) {
        return None;
    }
    let [a, b, c, d] = values.map(|v| if v <= 120 { f64::from(v) * 8.0 } else { 960.0 + f64::from(v - 120) * 30.0 });
    let (u, v) = (x.fract(), y.fract());
    let top = a + (b - a) * u;
    let bottom = c + (d - c) * u;
    Some(top + (bottom - top) * v)
}

/// Metres above the sea in and around Switzerland, at degrees.
pub fn altitude(lat: f64, lon: f64) -> Option<f64> {
    elevation((lon - 5.5) / 0.006, (47.92 - lat) / 0.004)
}

/// Quantise the origin, never the heading. The same survey serves the
/// replay panorama and Live's shaded relief.
#[derive(Clone, Copy, PartialEq)]
pub(super) struct Survey {
    x: f64,
    y: f64,
    base: f64,
}

impl Survey {
    pub(super) fn at(fix: &Fix) -> Option<Self> {
        if !fix.heading.is_finite() {
            return None;
        }
        let x = ((fix.lon.to_degrees() - 5.5) / 0.006 * 16.0).round() / 16.0;
        let y = ((47.92 - fix.lat.to_degrees()) / 0.004 * 16.0).round() / 16.0;
        Some(Self { x, y, base: elevation(x, y)? })
    }

    /// Trace a ray counterclockwise from east. Only new high points
    /// appear above nearer ground. Stop at the first gap in coverage.
    /// The visitor receives apparent slope, range and the surface normal
    /// (east, north, up), before normalisation.
    pub(super) fn trace(&self, angle: f64, mut visible: impl FnMut(f64, f64, [f64; 3])) -> f64 {
        let lon = 0.006 * 111195.0 * (47.92 - self.y * 0.004).to_radians().cos();
        let lat = 0.004 * 111195.0;
        let dx = angle.cos() / lon;
        let dy = -angle.sin() / lat;
        let mut peak = 0.;
        for dist in (1000..=40000).step_by(400) {
            let r = f64::from(dist);
            let (x, y) = (self.x + r * dx, self.y + r * dy);
            let Some(h) = elevation(x, y) else { break };
            let slope = (h - self.base - 3.0) / r - r / 12742000.0;
            if slope > peak {
                peak = slope;
                // Central differences rather than a discontinuous normal per grid cell.
                let east = elevation(x + 0.5, y).unwrap_or(h) - elevation(x - 0.5, y).unwrap_or(h);
                let south = elevation(x, y + 0.5).unwrap_or(h) - elevation(x, y - 0.5).unwrap_or(h);
                visible(slope, r, [-east / lon, south / lat, 1.]);
            }
        }
        peak
    }
}

pub struct Horizon {
    last: Option<Survey>,
    pub ridge: [[f32; 4]; 64],
}

impl Default for Horizon {
    fn default() -> Self {
        Self { last: None, ridge: [[0.0; 4]; 64] }
    }
}

impl Horizon {
    /// Return the texture coordinate of geographic east. Turning changes
    /// only the lookup angle. Resample after moving ~28 metres.
    pub fn update(&mut self, fix: &Fix) -> Option<f32> {
        let survey = Survey::at(fix)?;
        if self.last != Some(survey) {
            self.last = Some(survey);
            for (i, bin) in self.ridge.iter_mut().flatten().enumerate() {
                let slope = survey.trace(i as f64 * TAU / 256., |_, _, _| {});
                *bin = (0.5 + slope.atan() / PI) as f32;
            }
        }
        Some(0.25 + fix.heading / std::f32::consts::TAU)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn sampled_horizon_rotates_with_heading_and_falls_back_outside_grid() {
        let mut h = Horizon::default();
        let mut fix = Fix { lat: 46.69_f64.to_radians(), lon: 7.86_f64.to_radians(), ..Fix::default() };
        assert_eq!(h.update(&fix), Some(0.25));
        assert!(h.ridge.iter().flatten().any(|&v| v > 0.55));
        assert!(h.ridge.iter().flatten().all(|&v| v >= 0.5));
        let ridge = h.ridge;
        fix.heading = std::f32::consts::PI;
        assert_eq!(h.update(&fix), Some(0.75));
        assert_eq!(ridge, h.ridge);
        fix.lon = 0.0;
        assert_eq!(h.update(&fix), None);
    }
}
