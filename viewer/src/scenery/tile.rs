//! Web Mercator tiles, providers and their URLs (docs/scenery.md).
//! Angles are radians, like `analysis::route::Fix`.
use crate::analysis::route::{local_position, RADIUS};
use std::f64::consts::{PI, TAU};

/// Web Mercator's latitude limit (±85.0511°).
pub const MAX_LAT: f64 = 1.484_422_229_745_332;

/// What a layer asks for. Imagery resolves to a [`Source`] per tile.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum TileKind {
    Buildings,
    Imagery,
}

/// A tile provider. The discriminant is the native wire byte.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(u8)]
pub enum Source {
    /// OpenMapTiles vector tiles (MVT), `building` layer, z ≤ 14.
    OpenFreeMap = 0,
    /// swisstopo SWISSIMAGE JPEG, Switzerland only, z ≤ 20.
    SwissImage = 1,
    /// Esri World Imagery JPEG, z ≤ 19.
    Esri = 2,
    /// Google Map Tiles API satellite JPEG with the user's own key, z ≤ 20
    /// (Google goes to z22 in places; z20 matches SWISSIMAGE and keeps the
    /// billed tile count down).
    Google = 3,
    /// Browser range requests only. Excluded from the native wire below.
    #[cfg(target_arch = "wasm32")]
    Overture = 4,
    /// Land, water, trees and street furniture.
    #[cfg(target_arch = "wasm32")]
    OvertureBase = 5,
    /// Classified roads.
    #[cfg(target_arch = "wasm32")]
    OvertureRoads = 6,
    /// Terrain heights (elevation.rs), only with their layer on.
    Mapterhorn = 7,
    /// Heights of trees (canopy.rs).
    #[cfg(target_arch = "wasm32")]
    Canopy = 8,
    #[cfg(target_arch = "wasm32")]
    Surfaces = 9,
    /// Regional scenery vectors. Never requested over the native wire.
    #[cfg(target_arch = "wasm32")]
    Regional = 10,
}

impl Source {
    /// Those the AP pane's controller fetches.
    pub const WIRE: [Source; 5] = [Source::OpenFreeMap, Source::SwissImage, Source::Esri, Source::Google, Source::Mapterhorn];

    pub fn from_byte(b: u8) -> Option<Source> {
        Self::WIRE.into_iter().find(|&s| s as u8 == b)
    }

    pub fn max_zoom(self) -> u8 {
        match self {
            Source::OpenFreeMap => 14,
            #[cfg(target_arch = "wasm32")]
            Source::Overture | Source::OvertureRoads | Source::Surfaces | Source::Regional => 14,
            #[cfg(target_arch = "wasm32")]
            Source::OvertureBase => 13,
            Source::Mapterhorn => super::elevation::ZOOM,
            #[cfg(target_arch = "wasm32")]
            Source::Canopy => super::canopy::ZOOM,
            Source::SwissImage => 20,
            Source::Esri => 19,
            Source::Google => 20,
        }
    }

    /// The tile URL. OpenFreeMap needs the template from its TileJSON
    /// ([`openfreemap_template`]); Google a session ([`google_tile_url`]).
    pub fn url(self, tile: TileId, openfreemap: Option<&str>) -> Option<String> {
        let template = match self {
            #[cfg(target_arch = "wasm32")]
            Source::Regional => return super::regional::path(tile).map(str::to_owned),
            #[cfg(target_arch = "wasm32")]
            Source::Surfaces => {
                let version = super::mvt::surfaces::pack(tile)?;
                return Some(format!("./surfaces/{version}/{}-{}.pbf", tile.x, tile.y));
            }
            Source::OpenFreeMap => openfreemap?,
            Source::SwissImage => SWISSIMAGE,
            Source::Esri => ESRI,
            Source::Google => return None,
            Source::Mapterhorn => MAPTERHORN,
            #[cfg(target_arch = "wasm32")]
            Source::Overture | Source::OvertureBase | Source::OvertureRoads | Source::Canopy => return None,
        };
        Some(template.replace("{z}", &tile.z.to_string()).replace("{x}", &tile.x.to_string()).replace("{y}", &tile.y.to_string()))
    }

    /// Providers whose terms allow keeping tiles beyond the HTTP cache.
    pub fn persistable(self) -> bool {
        #[cfg(target_arch = "wasm32")]
        if matches!(self, Source::Surfaces | Source::Regional) { return true; }
        matches!(self, Source::OpenFreeMap | Source::SwissImage)
    }

    /// Extra detail with a fallback: its failures never pause other providers.
    pub fn optional(self) -> bool {
        #[cfg(target_arch = "wasm32")]
        return matches!(self, Source::Overture | Source::OvertureBase | Source::OvertureRoads | Source::Mapterhorn | Source::Canopy | Source::Surfaces | Source::Regional);
        #[cfg(not(target_arch = "wasm32"))]
        matches!(self, Source::Mapterhorn)
    }

    /// How long a tile may stay in memory: Google's policy asks clients to
    /// honour max-age, so its tiles are refetched (if still wanted) after
    /// an hour, well inside it. None: kept until evicted.
    pub fn max_age_ms(self) -> Option<f64> {
        (self == Source::Google).then_some(3_600_000.0)
    }

    /// The provider answered, but with its "no data here" placeholder.
    pub fn placeholder(self, bytes: &[u8]) -> bool {
        // Esri's grey "Map data not yet available" JPEG.
        self == Source::Esri && bytes.len() == 2521 && xxhash_rust::xxh3::xxh3_64(bytes) == ESRI_PLACEHOLDER
    }
}

/// OpenFreeMap's TileJSON. Its `tiles[0]` names the current planet build.
pub const OPENFREEMAP_TILEJSON: &str = "https://tiles.openfreemap.org/planet";
const OPENFREEMAP_PREFIX: &str = "https://tiles.openfreemap.org/";
pub const SWISSIMAGE: &str = "https://wmts.geo.admin.ch/1.0.0/ch.swisstopo.swissimage/default/current/3857/{z}/{x}/{y}.jpeg";
pub const ESRI: &str = "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}";
pub const MAPTERHORN: &str = "https://tiles.mapterhorn.com/{z}/{x}/{y}.webp";
/// Google Map Tiles API (docs/scenery.md § Google).
pub const GOOGLE: &str = "https://tile.googleapis.com";
const ESRI_PLACEHOLDER: u64 = 0x938a_e222_2ce6_a3c5;
/// Largest TileJSON document read (it is ~20 KiB).
pub const MAX_TILEJSON: usize = 1 << 20;

/// The `{z}/{x}/{y}` template from OpenFreeMap's TileJSON, accepted only
/// on OpenFreeMap's own host.
pub fn openfreemap_template(json: &[u8]) -> Result<String, String> {
    #[derive(serde::Deserialize)]
    struct TileJson {
        tiles: Vec<String>,
    }
    if json.len() > MAX_TILEJSON {
        return Err("TileJSON too large".into());
    }
    let doc: TileJson = serde_json::from_slice(json).map_err(|e| format!("TileJSON: {e}"))?;
    let url = doc.tiles.into_iter().next().ok_or("TileJSON without tiles")?;
    let path = url.strip_prefix(OPENFREEMAP_PREFIX).ok_or("TileJSON points off OpenFreeMap")?;
    let ok = path.len() <= 200
        && path.ends_with("/{z}/{x}/{y}.pbf")
        && path.matches('{').count() == 3
        && !path.contains("..")
        && path.bytes().all(|b| b.is_ascii_alphanumeric() || b"/_-.{}".contains(&b));
    if !ok {
        return Err(format!("unexpected TileJSON tile URL {url:?}"));
    }
    Ok(url)
}

/// Whether imagery may use Google's Map Tiles API right now (a usable
/// key, under its daily cap, not declined). Google is the imagery source
/// whenever it may; the free sources only fill in.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Google {
    #[default]
    Off,
    On,
}

/// An API key or session token safe to put in a query string unescaped.
pub fn google_token_ok(s: &str, max: usize) -> bool {
    (1..=max).contains(&s.len()) && s.bytes().all(|b| b.is_ascii_alphanumeric() || b"-_.".contains(&b))
}

/// A plausible API key (Google's are 39 characters).
pub fn google_key_ok(key: &str) -> bool {
    key.len() >= 20 && google_token_ok(key, 128)
}

pub fn google_session_url(key: &str) -> String {
    format!("{GOOGLE}/v1/createSession?key={key}")
}

pub fn google_tile_url(tile: TileId, session: &str, key: &str) -> String {
    format!("{GOOGLE}/v1/2dtiles/{}/{}/{}?session={session}&key={key}", tile.z, tile.x, tile.y)
}

/// One slippy-map tile.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct TileId {
    pub z: u8,
    pub x: u32,
    pub y: u32,
}

/// Fractional tile coordinates of (lat, lon) at zoom `z`.
pub fn mercator(lat: f64, lon: f64, z: u8) -> (f64, f64) {
    let n = f64::from(1u32 << z.min(30));
    let lat = lat.clamp(-MAX_LAT, MAX_LAT);
    let lon = (lon + PI).rem_euclid(TAU) - PI;
    ((lon + PI) / TAU * n, (1.0 - lat.tan().asinh() / PI) / 2.0 * n)
}

/// Inverse of [`mercator`].
pub fn unmercator(x: f64, y: f64, z: u8) -> (f64, f64) {
    let n = f64::from(1u32 << z.min(30));
    ((PI * (1.0 - 2.0 * y / n)).sinh().atan(), x / n * TAU - PI)
}

impl TileId {
    /// Valid coordinates for `z` ≤ 22.
    pub fn new(z: u8, x: u32, y: u32) -> Option<TileId> {
        (z <= 22 && x < 1 << z && y < 1 << z).then_some(TileId { z, x, y })
    }

    pub fn containing(lat: f64, lon: f64, z: u8) -> TileId {
        let z = z.min(22);
        let max = (1u32 << z) - 1;
        let (x, y) = mercator(lat, lon, z);
        TileId { z, x: (x.max(0.0) as u32).min(max), y: (y.max(0.0) as u32).min(max) }
    }

    /// (lat, lon) at `u`, `v` ∈ [0, 1] across the tile (v down, like MVT).
    pub fn lat_lon(self, u: f64, v: f64) -> (f64, f64) {
        unmercator(f64::from(self.x) + u, f64::from(self.y) + v, self.z)
    }

    /// (lat, lon) of the corners, clockwise from the north-west.
    pub fn corners(self) -> [(f64, f64); 4] {
        let ((north, west), (south, east)) = (self.lat_lon(0.0, 0.0), self.lat_lon(1.0, 1.0));
        [(north, west), (north, east), (south, east), (south, west)]
    }

    pub fn center(self) -> (f64, f64) {
        self.lat_lon(0.5, 0.5)
    }

    /// Ground metres across the tile at its centre latitude.
    pub fn width_m(self) -> f64 {
        TAU * RADIUS * self.center().0.cos() / f64::from(1u32 << self.z)
    }

    /// East/north metres of (`u`, `v`) from the tile centre: mesh a tile
    /// in these, then place it with `GeoFrame::enu_to_scene(center)`.
    pub fn local(self, u: f64, v: f64) -> (f64, f64) {
        local_position(self.center(), self.lat_lon(u, v))
    }

    /// The parent at zoom `z` (≤ self.z).
    pub fn ancestor(self, z: u8) -> TileId {
        let d = self.z - z.min(self.z);
        TileId { z: self.z - d, x: self.x >> d, y: self.y >> d }
    }
}

/// Tiles at zoom `z` within `radius` metres of (lat, lon), nearest
/// first, at most `max`.
pub fn around(lat: f64, lon: f64, radius: f64, z: u8, max: usize) -> Vec<TileId> {
    let z = z.min(22);
    let (cx, cy) = mercator(lat, lon, z);
    let size = TileId::containing(lat, lon, z).width_m();
    let reach = (radius.max(0.0) / size).min(64.0);
    let n = i64::from(1u32 << z);
    let span = reach.ceil() as i64;
    let mut found: Vec<(f64, TileId)> = Vec::new();
    for dy in -span..=span {
        for dx in -span..=span {
            let (x, y) = (cx.floor() as i64 + dx, cy.floor() as i64 + dy);
            if !(0..n).contains(&y) {
                continue;
            }
            // Distance from the point to the tile's nearest edge, in tiles.
            let ex = (x as f64 - cx).max(cx - (x + 1) as f64).max(0.0);
            let ey = (y as f64 - cy).max(cy - (y + 1) as f64).max(0.0);
            let d = ex.hypot(ey);
            if d <= reach {
                let tile = TileId { z, x: x.rem_euclid(n) as u32, y: y as u32 };
                let centre = (x as f64 + 0.5 - cx).hypot(y as f64 + 0.5 - cy);
                found.push((d + 1e-3 * centre, tile));
            }
        }
    }
    found.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
    found.dedup_by_key(|f| f.1);
    found.into_iter().take(max).map(|(_, t)| t).collect()
}

/// A coarse outline of Switzerland (lon, lat degrees), slightly inside
/// the border. SWISSIMAGE outside it is a blurred filler.
const SWITZERLAND: [(f64, f64); 33] = [
    (5.97, 46.15), (6.12, 46.14), (6.26, 46.25), (6.50, 46.38), (6.80, 46.38), (6.85, 46.17),
    (7.05, 45.95), (7.55, 45.99), (7.88, 45.95), (8.10, 46.12), (8.42, 46.30), (8.60, 46.12),
    (8.85, 45.98), (9.02, 45.86), (9.08, 46.05), (9.28, 46.48), (9.50, 46.32), (10.10, 46.24),
    (10.12, 46.44), (10.45, 46.55), (10.45, 46.86), (10.15, 46.96), (9.62, 47.05), (9.55, 47.30),
    (9.55, 47.50), (9.00, 47.67), (8.60, 47.75), (8.40, 47.58), (7.62, 47.56), (7.10, 47.48),
    (6.85, 47.33), (6.12, 46.60), (6.06, 46.40),
];

/// Point in the outline (radians).
pub fn in_switzerland(lat: f64, lon: f64) -> bool {
    let (x, y) = (lon.to_degrees(), lat.to_degrees());
    if !(5.9..=10.5).contains(&x) || !(45.8..=47.85).contains(&y) {
        return false;
    }
    let mut inside = false;
    let mut j = SWITZERLAND.len() - 1;
    for (i, &(xi, yi)) in SWITZERLAND.iter().enumerate() {
        let (xj, yj) = SWITZERLAND[j];
        if (yi > y) != (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// The imagery provider for a tile: Google while it may, else SWISSIMAGE
/// when the whole tile lies inside Switzerland, else Esri (also the
/// fallback when SWISSIMAGE has no data for it).
pub fn imagery_source(tile: TileId, google: Google) -> Source {
    match google {
        Google::On => Source::Google,
        Google::Off => free_source(tile),
    }
}

fn free_source(tile: TileId) -> Source {
    let swiss = tile.z <= Source::SwissImage.max_zoom() && tile.corners().iter().all(|&(lat, lon)| in_switzerland(lat, lon));
    if swiss {
        Source::SwissImage
    } else {
        Source::Esri
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn deg(lat: f64, lon: f64) -> (f64, f64) {
        (lat.to_radians(), lon.to_radians())
    }

    #[test]
    fn corners_are_those_of_the_tile() {
        let t = TileId { z: 18, x: 137_274, y: 91_812 };
        assert_eq!(t.corners(), [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)].map(|(u, v)| t.lat_lon(u, v)));
    }

    #[test]
    fn tiles_match_the_slippy_map_scheme() {
        let (lat, lon) = deg(47.378, 8.540);
        assert_eq!(TileId::containing(lat, lon, 14), TileId { z: 14, x: 8580, y: 5737 });
        let (lat, lon) = deg(48.8566, 2.3522);
        assert_eq!(TileId::containing(lat, lon, 14), TileId { z: 14, x: 8299, y: 5636 });
        let t = TileId { z: 14, x: 8580, y: 5737 };
        let (a, b) = t.lat_lon(0.0, 0.0);
        assert_eq!(TileId::containing(a - 1e-9, b + 1e-9, 14), t);
        let (u, v) = mercator(a, b, 14);
        assert!((u - 8580.0).abs() < 1e-9 && (v - 5737.0).abs() < 1e-9);
        assert!((t.width_m() - 1650.0).abs() < 10.0, "{}", t.width_m());
        let (e, n) = t.local(1.0, 0.0);
        assert!((e - t.width_m() / 2.0).abs() < 2.0 && (n - t.width_m() / 2.0).abs() < 2.0);
        assert_eq!(TileId::new(3, 8, 0), None);
        assert_eq!(t.ancestor(12), TileId { z: 12, x: 2145, y: 1434 });
        assert_eq!(TileId::containing(1.6, 3.2, 2), TileId { z: 2, x: 0, y: 0 });
    }

    #[test]
    fn tiles_around_are_nearest_first_and_bounded() {
        let (lat, lon) = deg(47.378, 8.540);
        let near = around(lat, lon, 150.0, 17, 64);
        assert_eq!(near[0], TileId::containing(lat, lon, 17));
        assert!((4..=16).contains(&near.len()), "{}", near.len());
        assert_eq!(around(lat, lon, 1e9, 17, 20).len(), 20);
        let ring = around(lat, lon, 600.0, 17, 1000);
        let centre = TileId::containing(lat, lon, 17);
        assert!(ring.iter().all(|t| t.x.abs_diff(centre.x) <= 4 && t.y.abs_diff(centre.y) <= 4));
        // The antimeridian wraps; the poles clamp.
        let wrap = around(0.0, PI - 1e-9, 2000.0, 14, 100);
        assert!(wrap.iter().any(|t| t.x == 0) && wrap.iter().any(|t| t.x == (1 << 14) - 1));
        assert!(!around(MAX_LAT, 0.0, 5000.0, 14, 100).is_empty());
    }

    #[test]
    fn imagery_prefers_swissimage_well_inside_switzerland() {
        for (lat, lon, swiss) in [
            (47.378, 8.540, true),  // Zürich
            (46.204, 6.143, true),  // Geneva
            (46.004, 8.951, true),  // Lugano
            (46.69, 7.86, true),    // Interlaken
            (47.70, 9.10, false),   // Lake Constance, Germany
            (47.40, 6.20, false),   // Franche-Comté
            (45.90, 10.40, false),  // Lombardy
            (48.8566, 2.3522, false),
        ] {
            let (a, b) = deg(lat, lon);
            assert_eq!(in_switzerland(a, b), swiss, "{lat} {lon}");
            let want = if swiss { Source::SwissImage } else { Source::Esri };
            let tile = TileId::containing(a, b, 17);
            assert_eq!(imagery_source(tile, Google::Off), want);
            assert_eq!(imagery_source(tile, Google::On), Source::Google);
        }
        // A tile straddling the border uses Esri.
        let (a, b) = deg(46.0, 8.0);
        assert_eq!(imagery_source(TileId::containing(a, b, 8), Google::Off), Source::Esri);
    }

    #[test]
    fn google_urls_carry_only_validated_tokens() {
        let key = "TEST_PLACEHOLDER_KEY_000000000000000000";
        assert!(google_key_ok(key));
        for bad in ["", "short", "has space in it 000000000", "a&b=c0000000000000000000", "x/../y000000000000000000", &"k".repeat(129)] {
            assert!(!google_key_ok(bad), "{bad:?}");
        }
        assert!(google_token_ok("abc-_.XYZ", 2048) && !google_token_ok("a?b", 2048) && !google_token_ok("", 9));
        let t = TileId { z: 17, x: 68404, y: 45898 };
        assert_eq!(google_tile_url(t, "SESSION", key), format!("https://tile.googleapis.com/v1/2dtiles/17/68404/45898?session=SESSION&key={key}"));
        assert_eq!(google_session_url(key), format!("https://tile.googleapis.com/v1/createSession?key={key}"));
        assert_eq!(Source::Google.url(t, None), None);
        assert!(!Source::Google.persistable() && Source::Google.max_age_ms().is_some() && Source::Esri.max_age_ms().is_none());
    }

    #[test]
    fn urls_follow_each_providers_axis_order() {
        let t = TileId { z: 17, x: 68404, y: 45898 };
        assert_eq!(Source::SwissImage.url(t, None).unwrap(), "https://wmts.geo.admin.ch/1.0.0/ch.swisstopo.swissimage/default/current/3857/17/68404/45898.jpeg");
        assert_eq!(Source::Esri.url(t, None).unwrap(), "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/17/45898/68404");
        assert_eq!(Source::OpenFreeMap.url(t, None), None);
        let json = br#"{"tilejson":"3.0.0","tiles":["https://tiles.openfreemap.org/planet/20261214_190122_pt/{z}/{x}/{y}.pbf"],"maxzoom":14}"#;
        let template = openfreemap_template(json).unwrap();
        assert_eq!(Source::OpenFreeMap.url(TileId { z: 14, x: 1, y: 2 }, Some(&template)).unwrap(), "https://tiles.openfreemap.org/planet/20261214_190122_pt/14/1/2.pbf");
        for bad in [
            &br#"{"tiles":["https://evil.example/{z}/{x}/{y}.pbf"]}"#[..],
            br#"{"tiles":["https://tiles.openfreemap.org/../x/{z}/{x}/{y}.pbf?a"]}"#,
            br#"{"tiles":[]}"#,
            br#"{"tiles":["https://tiles.openfreemap.org/p/{z}/{x}/{y}/{z}.pbf"]}"#,
            b"not json",
        ] {
            assert!(openfreemap_template(bad).is_err());
        }
        assert_eq!(Source::from_byte(2), Some(Source::Esri));
        assert_eq!(Source::from_byte(3), Some(Source::Google));
        assert_eq!(Source::from_byte(4), None);
        assert!(!Source::Esri.placeholder(&[0; 2521]));
    }
}
