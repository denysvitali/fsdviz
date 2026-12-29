//! Map projections of the sources, from and to WGS84 degrees. ETRS89, RGF93
//! and RDN2008 are taken as WGS84: they differ by the drift of the plate, a
//! few decimetres that the published data ignore as well.
use std::f64::consts::{FRAC_PI_4, PI};

const A: f64 = 6_378_137.;
const F: f64 = 1. / 298.257_222_101;
const E2: f64 = F * (2. - F);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Crs {
    /// Swiss CH1903+ / LV95, EPSG:2056. swisstopo's rigorous formulas: a
    /// centimetre from REFRAME.
    Lv95,
    /// The northern UTM zones on GRS80.
    Utm(u8),
    /// Slovenia's national grid, D96/TM, EPSG:3794.
    D96,
    /// France, EPSG:2154.
    Lambert93,
    /// EPSG:3857.
    Mercator,
}

impl Crs {
    pub fn epsg(code: u32) -> Option<Self> {
        Some(match code {
            2056 => Self::Lv95,
            2154 => Self::Lambert93,
            3794 => Self::D96,
            3857 => Self::Mercator,
            25828..=25838 => Self::Utm((code - 25800) as u8),
            32601..=32660 => Self::Utm((code - 32600) as u8),
            // Italy's RDN2008, easting first.
            7791..=7793 => Self::Utm((code - 7791 + 32) as u8),
            _ => return None,
        })
    }

    /// Easting and northing.
    pub fn project(self, latitude: f64, longitude: f64) -> [f64; 2] {
        let (lat, lon) = (latitude.to_radians(), longitude.to_radians());
        match self {
            Self::Lv95 => lv95(lat, lon),
            Self::Utm(zone) => transverse(lat, lon - (f64::from(zone) * 6. - 183.).to_radians(), 0.9996, 0.),
            Self::D96 => transverse(lat, lon - 15_f64.to_radians(), 0.9999, -5_000_000.),
            Self::Lambert93 => lambert93(lat, lon),
            Self::Mercator => [A * lon, A * lat.tan().asinh()],
        }
    }

    /// Latitude and longitude, searched from a place nearby.
    pub fn unproject(self, [e, n]: [f64; 2], near: (f64, f64)) -> (f64, f64) {
        const H: f64 = 1e-5;
        let (mut lat, mut lon) = near;
        for _ in 0..12 {
            let at = self.project(lat, lon);
            let (de, dn) = (e - at[0], n - at[1]);
            if de.hypot(dn) < 1e-5 { break; }
            let (a, b) = (self.project(lat + H, lon), self.project(lat, lon + H));
            let (ea, na, eb, nb) = (a[0] - at[0], a[1] - at[1], b[0] - at[0], b[1] - at[1]);
            let det = ea * nb - eb * na;
            lat += H * (de * nb - dn * eb) / det;
            lon += H * (ea * dn - na * de) / det;
        }
        (lat, lon)
    }
}

/// Isometric latitude for an eccentricity.
fn isometric(lat: f64, e: f64) -> f64 {
    lat.sin().atanh() - e * (e * lat.sin()).atanh()
}

fn lv95(lat: f64, lon: f64) -> [f64; 2] {
    // From ETRS89 to CH1903+ is a shift of the geocentre. The height matters
    // by a centimetre a kilometre.
    let p = map_format::geo::ecef(lat, lon, 500.) - glam::DVec3::new(674.374, 15.056, 405.346);
    // Bessel's ellipsoid.
    const A: f64 = 6_377_397.155;
    const E2: f64 = 0.006_674_372_230_614;
    let r = p.x.hypot(p.y);
    let mut lat = p.z.atan2(r * (1. - E2));
    for _ in 0..6 {
        let n = A / (1. - E2 * lat.sin().powi(2)).sqrt();
        lat = (p.z + E2 * n * lat.sin()).atan2(r);
    }
    let lon = p.y.atan2(p.x);
    // To a sphere, and from it to an oblique cylinder through Bern.
    let e = E2.sqrt();
    let (lat0, lon0) = ((46. + 57. / 60. + 8.66 / 3600_f64).to_radians(), (7. + 26. / 60. + 22.5 / 3600_f64).to_radians());
    let radius = A * (1. - E2).sqrt() / (1. - E2 * lat0.sin().powi(2));
    let alpha = (1. + E2 / (1. - E2) * lat0.cos().powi(4)).sqrt();
    let b0 = (lat0.sin() / alpha).asin();
    let s = alpha * (isometric(lat, e) - isometric(lat0, e)) + b0.sin().atanh();
    let (b, l) = (2. * (s.exp().atan() - FRAC_PI_4), alpha * (lon - lon0));
    let y = l.sin().atan2(b0.sin() * b.tan() + b0.cos() * l.cos());
    let x = (b0.cos() * b.sin() - b0.sin() * b.cos() * l.cos()).atanh();
    [2_600_000. + radius * y, 1_200_000. + radius * x]
}

/// Krüger's series, good to a millimetre within a zone.
fn transverse(lat: f64, dlon: f64, k0: f64, false_northing: f64) -> [f64; 2] {
    let n = F / (2. - F);
    let scale = k0 * A / (1. + n) * (1. + n * n / 4. + n.powi(4) / 64.);
    let series = [
        n / 2. - 2. / 3. * n * n + 5. / 16. * n.powi(3),
        13. / 48. * n * n - 3. / 5. * n.powi(3),
        61. / 240. * n.powi(3),
    ];
    let t = isometric(lat, E2.sqrt()).sinh();
    let (xi, eta) = (t.atan2(dlon.cos()), (dlon.sin() / t.hypot(1.)).atanh());
    let (mut e, mut north) = (eta, xi);
    for (j, a) in series.iter().enumerate() {
        let k = 2. * (j + 1) as f64;
        e += a * (k * xi).cos() * (k * eta).sinh();
        north += a * (k * xi).sin() * (k * eta).cosh();
    }
    [500_000. + scale * e, false_northing + scale * north]
}

/// Conic with two standard parallels, 44° and 49°.
fn lambert93(lat: f64, lon: f64) -> [f64; 2] {
    let e = E2.sqrt();
    let m = |lat: f64| lat.cos() / (1. - E2 * lat.sin().powi(2)).sqrt();
    let (a, b) = (44_f64.to_radians(), 49_f64.to_radians());
    let n = (m(a) / m(b)).ln() / (isometric(b, e) - isometric(a, e));
    let r = |lat: f64| A * m(a) / n * (n * (isometric(a, e) - isometric(lat, e))).exp();
    let angle = n * (lon - 3. * PI / 180.);
    [700_000. + r(lat) * angle.sin(), 6_600_000. + r(46.5_f64.to_radians()) - r(lat) * angle.cos()]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[track_caller]
    fn close(a: [f64; 2], b: [f64; 2], limit: f64) {
        assert!((a[0] - b[0]).hypot(a[1] - b[1]) < limit, "{a:?} {b:?}");
    }

    #[test]
    fn lv95_agrees_with_reframe() {
        // The origin, swisstopo's worked example, and its REFRAME service.
        for (lat, lon, en) in [
            (46.951082877, 7.438632495, [2_600_000., 1_200_000.]),
            (46.044130555, 8.730497222, [2_700_000.012, 1_100_000.025]),
            (46.0008, 8.9525, [2_717_275.843, 1_095_491.305]),
            (47.3779, 8.5403, [2_683_196.606, 1_248_035.302]),
            (46.2044, 6.1432, [2_500_016.011, 1_117_821.059]),
        ] {
            close(Crs::Lv95.project(lat, lon), en, 0.03);
        }
    }

    #[test]
    fn other_grids() {
        // Along the central meridian: the meridian's length, scaled. Then
        // Snyder's series.
        close(Crs::Utm(32).project(45., 9.), [500_000., 0.9996 * 4_984_944.378], 0.002);
        close(Crs::Utm(31).project(48.858222, 2.2945), [448_251.818, 5_411_935.123], 0.005);
        close(Crs::Lambert93.project(46.5, 3.), [700_000., 6_600_000.], 1e-6);
        close(Crs::Lambert93.project(48.8566, 2.3522), [652_469.02, 6_862_035.26], 0.05);
        close(Crs::Mercator.project(0., 180.), [20_037_508.343, 0.], 0.001);
        assert_eq!(Crs::epsg(25833), Some(Crs::Utm(33)));
        assert_eq!(Crs::epsg(7791), Some(Crs::Utm(32)));
        assert_eq!(Crs::epsg(4326), None);
    }

    #[test]
    fn national_grid_agrees_with_proj() {
        let grid = Crs::epsg(3794).unwrap();
        close(grid.project(46., 15.), [500_000., 95_576.317_74], 0.001);
        close(grid.project(46., 14.5), [461_272.240_00, 95_697.874_55], 0.001);
    }

    #[test]
    fn round_trips() {
        for crs in [Crs::Lv95, Crs::Utm(32), Crs::D96, Crs::Lambert93, Crs::Mercator] {
            let (lat, lon) = crs.unproject(crs.project(47.1, 8.2), (46.9, 8.));
            assert!((lat - 47.1).abs() < 1e-9 && (lon - 8.2).abs() < 1e-9, "{crs:?} {lat} {lon}");
        }
    }
}
