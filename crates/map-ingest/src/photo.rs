//! Aerial photos with a pixel of at most 25 cm.
use crate::cache::{hash, Check, Entry, Store};
use crate::crs::Crs;
use crate::stac;
use crate::{Error, LocalFile, PhotoSource, SourceInfo};
use map_format::TileId;
use map_core::{Feature, Frame, Geometry, Photo, Sheet, MARGIN, P};
use rayon::prelude::*;
use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, BTreeSet};
use std::io::BufReader;
use std::path::Path;
use std::sync::Arc;
use tiff::decoder::{Decoder, DecodingResult};
use tiff::tags::Tag;

const BLOCK: i64 = Sheet::BLOCK as i64;
/// Metres beyond the unit: enough for a crossing on its edge.
const BEYOND: f64 = 60.;

type Files = BTreeMap<String, Entry>;

/// How sheets are asked for. They are numbered to the east and north.
#[derive(Clone, Debug)]
enum Service {
    /// swisstopo's catalogue: a kilometre each, several flights.
    Swissimage,
    Wms { url: &'static str, layer: &'static str },
    /// Web map tiles of this level.
    Tiles { url: &'static str, z: u8 },
    /// One file, by its path in the cache.
    Local(String),
}

#[derive(Clone, Debug)]
pub struct Provider {
    id: String,
    crs: Crs,
    epsg: u32,
    /// Metres of the projection a pixel.
    step: f64,
    /// Pixels along a sheet.
    side: i64,
    /// Of the raster's corner in pixels from the projection's origin, east
    /// and south.
    origin: [f64; 2],
    service: Service,
    bounds: Option<[f64; 4]>,
    credit: String,
    license: String,
    url: String,
}

const CC_BY: &str = "https://creativecommons.org/licenses/by/4.0/";

/// Points to cover in one tile frame, with their search radii in metres.
pub type Targets = (Frame, Vec<(P, f64)>);

fn provider(id: &str) -> Option<Provider> {
    let of = |epsg, step, side, service: Service, credit: &str, license: &str| {
        let url = match service {
            Service::Wms { url, .. } | Service::Tiles { url, .. } => url,
            _ => "https://www.swisstopo.admin.ch/en/orthoimage-swissimage-10",
        };
        Some(Provider {
            bounds: None, id: id.into(), crs: Crs::epsg(epsg)?, epsg, step, side, origin: [0.; 2], url: url.into(), service, credit: credit.into(), license: license.into(),
        })
    };
    match id {
        "swissimage" => of(2056, 0.1, 10_000, Service::Swissimage, "© swisstopo", "https://www.swisstopo.admin.ch/en/terms-of-use-free-geodata-and-geoservices"),
        "lombardy" => of(7791, 0.2, 2500, Service::Wms {
            url: "https://www.cartografia.servizirl.it/arcgis5/services/BaseMap/Ortofoto2024/ImageServer/WMSServer", layer: "0",
        }, "Ortofoto 2024 © MASAF, AgEA / Regione Lombardia", CC_BY),
        "bolzano-2023" => of(25832, 0.2, 2000, Service::Wms {
            url: "https://geoservices.buergernetz.bz.it/mapproxy/ows", layer: "p_bz-Orthoimagery:Aerial-2023-RGB",
        }, "Ortofoto 2023 © Provincia Autonoma di Bolzano – Alto Adige", CC_BY),
        "lazio-2020" => of(25833, 0.2, 2000, Service::Wms {
            url: "https://geoportale.regione.lazio.it/geoserver/ows", layer: "geonode:2020_AGEA_25833_COG",
        }, "Ortofoto AGEA 2020 © Regione Lazio", CC_BY),
        "campania-2020" => of(25833, 0.2, 2000, Service::Wms {
            url: "https://geomaps.regione.campania.it/server/services/AGEA/sinfonia_ambiente_sde_agea_2020/ImageServer/WMSServer",
            layer: "sinfonia_ambiente_sde_agea_2020",
        }, "Ortofoto AGEA 2020 © Regione Campania", CC_BY),
        "berlin" => of(25833, 0.2, 2500, Service::Wms { url: "https://gdi.berlin.de/services/wms/truedop_2026", layer: "truedop_2026" },
            "Geoportal Berlin, TrueDOP20RGBI 2026", "https://www.govdata.de/dl-de/zero-2-0"),
        "stuttgart" => of(25832, 0.2, 2500, Service::Wms {
            url: "https://owsproxy.lgl-bw.de/owsproxy/ows/WMS_LGL-BW_ATKIS_HIST_DOP_20_RGB", layer: "2023-2022_DOP_20_RGB",
        }, "LGL-BW, Datenlizenz Deutschland - Namensnennung - Version 2.0, www.lgl-bw.de", "https://www.govdata.de/dl-de/by-2-0"),
        "france" => of(2154, 0.2, 2500, Service::Wms { url: "https://data.geopf.fr/wms-r/wms", layer: "ORTHOIMAGERY.ORTHOPHOTOS" },
            "IGN – BD ORTHO", "https://www.etalab.gouv.fr/licence-ouverte-open-licence/"),
        "slovenia" => of(3857, 0.25, 2000, Service::Wms { url: "https://ipi.eprostor.gov.si/wms-si-gurs-dts/wms", layer: "SI.GURS.ZPDZ:DOF025_3857" },
            "Geodetska uprava Republike Slovenije – DOF025", CC_BY),
        "slovenia-2023" => of(3794, 0.25, 2000, Service::Wms {
            url: "https://geohub.gov.si/ags/services/TEMELJNE_KARTE/DOF2023_SI/MapServer/WMSServer", layer: "0",
        }, "Geodetska uprava Republike Slovenije – DOF 2023 (2021–2023)", CC_BY),
        "austria" => of(3857, web_pixel(19), 256, Service::Tiles {
            url: "https://mapsneu.wien.gv.at/basemap/bmaporthofoto30cm/normal/google3857/{z}/{y}/{x}.jpeg", z: 19,
        }, "Datenquelle: basemap.at", CC_BY),
        _ => None,
    }
}

fn web_pixel(z: u8) -> f64 {
    std::f64::consts::TAU * 6_378_137. / 256. / f64::from(1u32 << z)
}

/// Column and row from the raster's corner, down the image.
type Cell = (i64, i64);

impl Provider {
    pub fn named(id: &str) -> Result<Self, Error> {
        provider(id).ok_or_else(|| Error(format!("Unknown photo provider {id}")))
    }

    /// A projected GeoTIFF with north up, once it is in the cache.
    pub fn local(cache: &Path, file: &LocalFile) -> Result<Self, Error> {
        let path = cache.join(file.cached("photo"));
        let mut tiff = open(&path)?;
        let numbers = |tiff: &mut Decoder<_>, tag| tiff.get_tag_f64_vec(tag).map_err(Error::at(&path));
        let (scale, tie) = (numbers(&mut tiff, Tag::ModelPixelScaleTag)?, numbers(&mut tiff, Tag::ModelTiepointTag)?);
        let keys = tiff.get_tag_u32_vec(Tag::GeoKeyDirectoryTag).map_err(Error::at(&path))?;
        // The projection's code, and whether places are pixels' middles.
        let key = |id| keys.chunks_exact(4).skip(1).find(|k| k[0] == id && k[1] == 0).map(|k| k[3]);
        let (Some(crs), &[step, vertical, ..], &[i, j, _, x, y, ..]) = (key(3072).and_then(Crs::epsg), &scale[..], &tie[..]) else {
            return Err(Error(format!("{}: needs one of the supported projections and a plain scale", path.display())));
        };
        if step > 0.25 || (step - vertical).abs() > 1e-9 { return Err(Error(format!("{}: pixels must be square and at most 25 cm", path.display()))); }
        let middle = if key(1025) == Some(2) { 0.5 } else { 0. };
        Ok(Self {
            bounds: None, id: file.id()?, crs, epsg: key(3072).unwrap_or_default(), step, side: 1 << 32, origin: [x / step - i - middle, -y / step - j - middle],
            service: Service::Local(file.cached("photo")), credit: file.credit.clone(), license: file.license.clone(), url: String::new(),
        })
    }

    pub fn read(cache: &Path, source: &PhotoSource) -> Result<Self, Error> {
        match source {
            PhotoSource::Named(id) => Self::named(id),
            PhotoSource::File(file) => Self::local(cache, file),
        }
    }

    /// Apply the same rule to downloads, offline decoding and tile digests.
    pub fn scoped(mut self, bounds: Option<&crate::PlazaBounds>) -> Self {
        if let Some(crate::PlazaBounds::BySource(areas)) = bounds {
            self.bounds = areas.get(&self.id).copied();
        }
        self
    }

    /// Pixels from the raster's corner, not whole.
    fn pixel(&self, frame: &Frame, p: P) -> P {
        let (lat, lon) = frame.unproject(p);
        let [e, n] = self.crs.project(lat, lon);
        P::new(e / self.step - self.origin[0], -n / self.step - self.origin[1])
    }

    /// Numbers to the east and north, as in the file names.
    fn name(&self, (i, j): Cell) -> String {
        format!("{i}_{}", -(j + 1))
    }

    /// Where the lock has each sheet of a unit.
    fn sheets<'a>(&self, files: &'a Files, unit: TileId) -> BTreeMap<Cell, &'a str> {
        if let Service::Local(path) = &self.service {
            return files.get_key_value(path).map(|f| ((0, 0), f.0.as_str())).into_iter().collect();
        }
        let prefix = match self.service {
            Service::Swissimage => self.folder(unit),
            _ => format!("photo/{}/", self.id),
        };
        files.range(prefix.clone()..).map(|f| f.0.as_str()).take_while(|p| p.starts_with(&prefix)).filter_map(|path| {
            let mut numbers = path.rsplit('/').next()?.split('.').next()?.split('_');
            Some(((numbers.next()?.parse().ok()?, -numbers.next()?.parse::<i64>().ok()? - 1), path))
        }).collect()
    }

    fn folder(&self, unit: TileId) -> String {
        format!("photo/{}/{}-{}/", self.id, unit.x, unit.y)
    }

    fn cells(&self, blocks: &BTreeSet<Cell>) -> BTreeSet<Cell> {
        blocks.iter().flat_map(|&(x, y)| {
            let range = |b: i64| (b * BLOCK).div_euclid(self.side)..=((b + 1) * BLOCK - 1).div_euclid(self.side);
            range(y).flat_map(move |j| range(x).map(move |i| (i, j)))
        }).collect()
    }

    /// Hashes of the sheets a unit is made of.
    pub fn hashes<'a>(&self, files: &'a Files, frame: &Frame, roads: &[(P, f64)]) -> Vec<&'a str> {
        let sheets = self.sheets(files, frame.tile);
        self.cells(&self.blocks(frame, roads)).iter().filter_map(|c| Some(files[*sheets.get(c)?].sha256.as_str())).collect()
    }

    /// Blocks around roads.
    fn blocks(&self, frame: &Frame, roads: &[(P, f64)]) -> BTreeSet<Cell> {
        let placed = placed(self, frame);
        let scale = placed.matrix.determinant().abs().sqrt();
        roads.iter().filter(|&&(p, _)| self.bounds.is_none_or(|area| {
            let (lat, lon) = frame.unproject(p);
            crate::PlazaBounds::All(area).covers(None, lat, lon)
        })).flat_map(|&(p, near)| {
            let (at, near) = (placed.pixel(p), near * scale);
            let block = |v: f64| (v.floor() as i64).div_euclid(BLOCK);
            let ((x0, y0), (x1, y1)) = ((block(at.x - near), block(at.y - near)), (block(at.x + near), block(at.y + near)));
            (y0..=y1).flat_map(move |y| (x0..=x1).map(move |x| (x, y))).filter(move |&(x, y)| {
                let corner = P::new(x as f64, y as f64) * BLOCK as f64;
                at.distance(at.clamp(corner, corner + BLOCK as f64)) <= near
            })
        }).filter(|b| b.0 >= 0 && b.1 >= 0 || !matches!(self.service, Service::Local(_))).collect()
    }

    /// Stages what these units need. Each is given with its roads.
    pub fn fetch(&self, store: &Store, units: &[Targets], catalogue: &mut stac::Index<'_>) -> Result<SourceInfo, Error> {
        let mut version = String::new();
        let cells: BTreeSet<Cell> = units.iter().flat_map(|(frame, roads)| self.cells(&self.blocks(frame, roads))).collect();
        match self.service {
            Service::Swissimage => {
                let mut flights = stac::Flights::new();
                for (frame, _) in units {
                    let reach = P::splat(frame.side / 2. + MARGIN + 100.);
                    let ((south, west), (north, east)) = (frame.unproject(-reach), frame.unproject(reach));
                    catalogue.collect(store, stac::Product::Photo, [west, south, east, north], &mut flights, |_| true)?;
                }
                let sheets: Vec<_> = flights.iter().filter(|f| cells.contains(f.0)).collect();
                if sheets.is_empty() { return Err(Error("no coverage".into())); }
                let wanted: Vec<_> = units.iter().map(|(frame, roads)| (frame.tile, self.blocks(frame, roads))).collect();
                sheets.par_iter().try_for_each(|&(&cell, flight)| self.keep(store, cell, flight, &wanted))?;
                version = sheets.iter().map(|s| s.1 .0.as_str()).collect::<BTreeSet<_>>().into_iter().collect::<Vec<_>>().join(", ");
            }
            Service::Local(_) => {}
            _ => {
                let found = cells.par_iter().map(|&(i, j)| {
                    let name = self.name((i, j));
                    if let Service::Tiles { url, z } = self.service {
                        let half = 1 << (z - 1);
                        let url = url.replace("{z}", &z.to_string()).replace("{x}", &(i + half).to_string()).replace("{y}", &(j + half).to_string());
                        return store.get(&format!("photo/{}/{name}.jpeg", self.id), &url, Check::Starts(&[0xff, 0xd8]));
                    }
                    let Service::Wms { url, layer } = self.service else { unreachable!() };
                    let metres = |v: i64| (v * self.side) as f64 * self.step;
                    let url = format!(
                        "{url}?SERVICE=WMS&VERSION=1.3.0&REQUEST=GetMap&LAYERS={layer}&STYLES=&CRS=EPSG:{}&FORMAT=image/png&TRANSPARENT=TRUE&WIDTH={side}&HEIGHT={side}&BBOX={},{},{},{}",
                        self.epsg, metres(i), metres(-j - 1), metres(i + 1), metres(-j), side = self.side,
                    );
                    store.get(&format!("photo/{}/{name}.png", self.id), &url, Check::Starts(b"\x89PNG"))
                }).collect::<Result<Vec<_>, _>>()?;
                if !found.contains(&true) { return Err(Error("no coverage".into())); }
            }
        }
        Ok(SourceInfo { id: self.id.clone(), version, credit: self.credit.clone(), license: self.license.clone(), url: self.url.clone() })
    }

    /// A sheet is 70 MB, most of it far from any road. Checks it as a whole,
    /// then keeps the tiles that each unit needs. Their hash is in the name.
    fn keep(&self, store: &Store, cell: Cell, (year, url, sha): &stac::Flight, units: &[(TileId, BTreeSet<Cell>)]) -> Result<(), Error> {
        // All sheets are cut the same way.
        let grid = Chunks { x: cell.0 * self.side, y: cell.1 * self.side, width: self.side as u32, height: self.side as u32, w: 256, h: 256 };
        let whole = store.root.join(format!("photo/{}/{year}/{}.tif", self.id, self.name(cell)));
        let mut sheet = vec![];
        for (unit, blocks) in units {
            let tiles = grid.touching(blocks);
            if tiles.is_empty() { continue; }
            let key = crate::cache::hex(&Sha256::digest(format!("{sha} {tiles:?}"))[..6]);
            let path = format!("{}{}_{year}_{key}.tif", self.folder(*unit), self.name(cell));
            if !store.root.join(&path).exists() {
                if sheet.is_empty() {
                    if !hash::<Sha256>(&whole).is_ok_and(|h| h.0 == *sha) && store.download::<Sha256>(&whole, url, Check::Sha256(sha))?.is_none() {
                        return Err(Error(format!("{url}: not found")));
                    }
                    sheet = std::fs::read(&whole).map_err(Error::at(&whole))?;
                }
                let part = thin(&sheet, &tiles).ok_or_else(|| Error(format!("{url}: unexpected layout")))?;
                crate::cache::write(&store.root.join(&path), &part)?;
            }
            store.made(&path)?;
        }
        let _ = std::fs::remove_file(whole);
        Ok(())
    }
}

/// Copies a file into the cache.
pub fn adopt(store: &Store, file: &LocalFile, folder: &str) -> Result<SourceInfo, Error> {
    let path = file.cached(folder);
    let full = store.root.join(&path);
    let (sha, _) = hash::<Sha256>(&file.path).map_err(Error::at(&file.path))?;
    if !hash::<Sha256>(&full).is_ok_and(|h| h.0 == sha) {
        crate::cache::write(&full, &std::fs::read(&file.path).map_err(Error::at(&file.path))?)?;
    }
    store.made(&path)?;
    Ok(SourceInfo { id: file.id()?, version: sha[..12].into(), credit: file.credit.clone(), license: file.license.clone(), url: String::new() })
}

/// Without blocks yet: the map from a unit's plane to the raster, to the
/// second order. What is left is below a centimetre.
fn placed(provider: &Provider, frame: &Frame) -> Sheet {
    const H: f64 = 800.;
    let at = |x: f64, y: f64| provider.pixel(frame, P::new(x, y) * H);
    let (o, e, w, n, s) = (at(0., 0.), at(1., 0.), at(-1., 0.), at(0., 1.), at(0., -1.));
    let xy = (at(1., 1.) - at(1., -1.) - at(-1., 1.) + at(-1., -1.)) / 4.;
    Sheet {
        columns: 0, blocks: vec![], origin: o,
        matrix: glam::DMat2::from_cols((e - w) / (2. * H), (n - s) / (2. * H)),
        bend: [(e + w - 2. * o) / 2., xy, (n + s - 2. * o) / 2.].map(|v| v / (H * H)),
    }
}

/// Points along the roads that vehicles use, a few metres apart, and how far
/// beside them there may be paint: half a carriageway, a stop or parked cars,
/// and some metres of error.
pub fn roads(frame: &Frame, features: &[Feature], plaza_bbox: Option<&crate::PlazaBounds>) -> Vec<(P, f64)> {
    const APART: f64 = 8.;
    let reach = frame.side / 2. + BEYOND;
    let mut out: Vec<_> = crate::plazas::photo_points(frame, features).into_iter()
        .filter(|p| p.abs().max_element() <= reach + 66.).map(|p| (p, 96.)).collect();
    for f in features {
        // One point can stand for an entire bank. Include both approaches
        // even when the width/lanes are missing or change at the roof.
        if let Geometry::Point(p) = f.geometry {
            if f.is("barrier", "toll_booth") && !f.is("location", "underground") && p.abs().max_element() <= reach + 66. {
                out.push((p, 96.));
            }
            continue;
        }
        if plaza_bbox.is_some() { continue; }
        let Geometry::Line(line) = &f.geometry else { continue };
        let class = f.tag("highway").unwrap_or_default();
        let near = match class.trim_end_matches("_link") {
            "motorway" | "trunk" => {
                // The ordinary 16 m strip leaves holes between the two
                // carriageways of a wide plaza. Include its outer stripes.
                let lanes = f.tag("lanes").and_then(|s| s.trim().parse::<u32>().ok()).filter(|&n| n <= 24).unwrap_or(0);
                let width = ["width:carriageway", "width"].iter().find_map(|key| {
                    f.tag(key)?.trim().trim_end_matches('m').trim().replace(',', ".").parse::<f64>().ok().filter(|w| (1.8..=120.).contains(w))
                });
                (width.unwrap_or(5. * f64::from(lanes)) * 0.5 + 5.).max(16.)
            }
            "primary" | "secondary" | "tertiary" | "busway" => 16.,
            "unclassified" | "residential" | "living_street" | "road" => 12.,
            "service" if !f.is("service", "driveway") => 8.,
            _ => continue,
        };
        if f.is("tunnel", "yes") { continue; }
        for w in line.windows(2) {
            let n = (w[0].1.distance(w[1].1) / APART).ceil().max(1.);
            out.extend((0..=n as usize).map(|i| w[0].1.lerp(w[1].1, i as f64 / n)).filter(|p| p.abs().max_element() <= reach).map(|p| (p, near)));
        }
    }
    if let Some(bounds) = plaza_bbox {
        // Test the bank centre, not the tile or the photo sheet. The
        // same spot must get the same photo from either side of a seam.
        out.retain(|&(p, _)| {
            let (lat, lon) = frame.unproject(p);
            bounds.covers(None, lat, lon)
        });
    }
    out
}

fn filter_uncovered(photo: &Photo, roads: &mut Vec<(P, f64)>) {
    let around = [P::ZERO, P::X, P::Y, -P::X, -P::Y];
    roads.retain(|&(p, near)| around.iter().any(|&d| photo.at(p + d * near).is_none()));
}

/// Only check fallback imagery for points in this provider's own area.
/// Fetch and offline lock validation must agree on which providers were needed.
pub fn needed(cache: &Path, files: &Files, units: Vec<Targets>, earlier: &[(u32, Provider)]) -> Result<Vec<Targets>, Error> {
    if earlier.is_empty() { return Ok(units); }
    Ok(units.into_par_iter().map(|(frame, roads)| {
        Ok((frame, uncovered(cache, files, &frame, &roads, earlier)?))
    }).collect::<Result<Vec<_>, Error>>()?.into_iter().filter(|(_, roads)| !roads.is_empty()).collect())
}

fn uncovered(cache: &Path, files: &Files, frame: &Frame, roads: &[(P, f64)], providers: &[(u32, Provider)]) -> Result<Vec<(P, f64)>, Error> {
    let mut remaining = roads.to_vec();
    if let Some(photo) = load(cache, files, frame, roads, providers)? {
        filter_uncovered(&photo, &mut remaining);
    }
    Ok(remaining)
}

/// The photo of a unit along its roads. Later providers fill in where the
/// first has no image. None if nobody has.
pub fn load(cache: &Path, files: &Files, frame: &Frame, roads: &[(P, f64)], providers: &[(u32, Provider)]) -> Result<Option<Photo>, Error> {
    let mut photo: Option<Photo> = None;
    let mut roads = roads.to_vec();
    for (source, provider) in providers {
        if let Some(photo) = &photo {
            filter_uncovered(photo, &mut roads);
        }
        let Some(sheet) = sheet(cache, files, frame, &roads, provider)? else { continue };
        let resolution = sheet.matrix.determinant().abs().sqrt().recip();
        let photo = photo.get_or_insert(Photo { sheets: vec![], resolution, source: *source });
        photo.resolution = photo.resolution.min(resolution);
        photo.sheets.push(sheet);
    }
    Ok(photo)
}

/// Pixels of a sheet: where they go, how wide a row is, and values from the
/// top. Channels are RGB, with alpha or infrared after them.
struct Part {
    x: i64,
    y: i64,
    width: usize,
    /// Values from one row to the next.
    stride: usize,
    channels: usize,
    alpha: bool,
    data: Vec<u8>,
}

fn sheet(cache: &Path, files: &Files, frame: &Frame, roads: &[(P, f64)], provider: &Provider) -> Result<Option<Sheet>, Error> {
    let wanted = provider.blocks(frame, roads);
    let cells = provider.cells(&wanted);
    let corner = |f: fn(i64, i64) -> i64| wanted.iter().copied().reduce(|a, b| (f(a.0, b.0), f(a.1, b.1)));
    let (Some(lo), Some(hi)) = (corner(i64::min), corner(i64::max)) else { return Ok(None) };
    let columns = (hi.0 - lo.0 + 1) as usize;
    let index = |b: Cell| (b.1 - lo.1) as usize * columns + (b.0 - lo.0) as usize;
    // Black until something is known, None where nothing is wanted.
    let mut blocks: Vec<Option<Vec<[u8; 3]>>> = vec![None; columns * (hi.1 - lo.1 + 1) as usize];
    for &b in &wanted { blocks[index(b)] = Some(vec![[0; 3]; Sheet::BLOCK * Sheet::BLOCK]); }
    let mut put = |part: Part| {
        for (row, line) in part.data.chunks(part.stride).enumerate() {
            let y = part.y + row as i64;
            let mut x = part.x;
            for pixels in split(line, part.width, part.channels, x) {
                let (i, j) = (x.div_euclid(BLOCK), y.div_euclid(BLOCK));
                let inside = (lo.0..=hi.0).contains(&i) && (lo.1..=hi.1).contains(&j);
                if let Some(block) = inside.then(|| blocks[index((i, j))].as_mut()).flatten() {
                    let start = (y.rem_euclid(BLOCK) * BLOCK + x.rem_euclid(BLOCK)) as usize;
                    for (to, from) in block[start..].iter_mut().zip(pixels.chunks_exact(part.channels)) {
                        if !part.alpha || from[part.channels - 1] > 0 { *to = [from[0], from[1], from[2]]; }
                    }
                }
                x += (pixels.len() / part.channels) as i64;
            }
        }
    };
    let sheets = provider.sheets(files, frame.tile);
    for (cell, path) in cells.iter().filter_map(|c| Some((c, sheets.get(c)?))) {
        let path = cache.join(path);
        let (x, y) = (cell.0 * provider.side, cell.1 * provider.side);
        if path.extension().is_some_and(|e| e == "tif") {
            tiles(&path, x, y, &wanted, &mut put)?;
        } else if let Some(part) = image(&path, x, y, provider.side)? {
            put(part);
        }
    }
    let blocks: Vec<Option<Arc<[_]>>> = blocks.into_iter().map(|b| b.filter(|b| b.iter().any(|c| *c != [0; 3])).map(Into::into)).collect();
    if blocks.iter().all(Option::is_none) { return Ok(None); }
    let placed = placed(provider, frame);
    Ok(Some(Sheet { columns, blocks, origin: placed.origin - P::new((lo.0 * BLOCK) as f64, (lo.1 * BLOCK) as f64), ..placed }))
}

/// Cuts a row that starts at `x` where blocks end.
fn split(row: &[u8], width: usize, channels: usize, x: i64) -> impl Iterator<Item = &[u8]> {
    let row = &row[..width * channels];
    let first = ((BLOCK - x.rem_euclid(BLOCK)) as usize * channels).min(row.len());
    let (a, b) = row.split_at(first);
    std::iter::once(a).chain(b.chunks(Sheet::BLOCK * channels))
}

/// The tiles or strips of a TIFF, by where its corner lies.
struct Chunks {
    x: i64,
    y: i64,
    width: u32,
    height: u32,
    w: u32,
    h: u32,
}

impl Chunks {
    /// The corner of one.
    fn corner(&self, i: u32) -> Cell {
        let across = self.width.div_ceil(self.w);
        (self.x + i64::from(i % across * self.w), self.y + i64::from(i / across * self.h))
    }

    /// Those that touch some of these blocks.
    fn touching(&self, blocks: &BTreeSet<Cell>) -> Vec<u32> {
        let range = |a: i64, n: u32| a.div_euclid(BLOCK)..=(a + i64::from(n) - 1).div_euclid(BLOCK);
        (0..self.width.div_ceil(self.w) * self.height.div_ceil(self.h)).filter(|&i| {
            let (x, y) = self.corner(i);
            range(y, self.h).any(|j| range(x, self.w).any(|i| blocks.contains(&(i, j))))
        }).collect()
    }
}

/// A cloud optimised GeoTIFF with only some tiles of its first image, and no
/// smaller versions. None if it isn't laid out as expected.
fn thin(tiff: &[u8], keep: &[u32]) -> Option<Vec<u8>> {
    let long = |b: &[u8], at: usize| Some(u32::from_le_bytes(b.get(at..at + 4)?.try_into().ok()?));
    let short = |at: usize| Some(usize::from(u16::from_le_bytes(tiff.get(at..at + 2)?.try_into().ok()?)));
    if !tiff.starts_with(b"II*\0") { return None; }
    // Where a directory has the offsets and sizes of its tiles, how many
    // there are, and where it points to the next.
    let directory = |at: usize| {
        let n = short(at)?;
        let find = |tag| (0..n).map(|i| at + 2 + 12 * i).find(|&e| short(e) == Some(tag)).filter(|&e| short(e + 2) == Some(4));
        let (offsets, sizes) = (find(324)?, find(325)?);
        let count = long(tiff, offsets + 4)? as usize;
        (count > 1 && long(tiff, sizes + 4)? as usize == count)
            .then_some((long(tiff, offsets + 8)? as usize, long(tiff, sizes + 8)? as usize, count, at + 2 + 12 * n))
    };
    let first = directory(long(tiff, 4)? as usize)?;
    // All directories come before all tiles.
    let (mut head, mut next) = (u32::MAX, Some(first));
    while let Some((offsets, _, count, link)) = next {
        for i in 0..count { head = head.min(long(tiff, offsets + 4 * i).filter(|o| *o > 0).unwrap_or(u32::MAX)); }
        next = match long(tiff, link)? { 0 => None, at => Some(directory(at as usize)?) };
    }
    let mut out = tiff.get(..head as usize)?.to_vec();
    let (offsets, sizes, count, link) = first;
    out.get_mut(link..link + 4)?.fill(0);
    for table in [offsets, sizes] { out.get_mut(table..table + 4 * count)?.fill(0); }
    for i in keep.iter().map(|i| *i as usize) {
        if i >= count { return None; }
        let (from, size) = (long(tiff, offsets + 4 * i)?, long(tiff, sizes + 4 * i)?);
        let to = out.len() as u32;
        out.extend(tiff.get(from as usize..from as usize + size as usize)?);
        out[offsets + 4 * i..][..4].copy_from_slice(&to.to_le_bytes());
        out[sizes + 4 * i..][..4].copy_from_slice(&size.to_le_bytes());
    }
    Some(out)
}

fn open(path: &Path) -> Result<Decoder<BufReader<std::fs::File>>, Error> {
    Decoder::new(BufReader::new(std::fs::File::open(path).map_err(Error::at(path))?)).map_err(Error::at(path))
}

/// Reads those tiles or strips of a TIFF that touch wanted blocks.
fn tiles(path: &Path, x: i64, y: i64, wanted: &BTreeSet<Cell>, put: &mut impl FnMut(Part)) -> Result<(), Error> {
    let mut tiff = open(path)?;
    let (width, height) = tiff.dimensions().map_err(Error::at(path))?;
    let (w, h) = tiff.chunk_dimensions();
    let channels = match tiff.colortype().map_err(Error::at(path))? {
        tiff::ColorType::RGB(8) | tiff::ColorType::YCbCr(8) => 3,
        tiff::ColorType::RGBA(8) | tiff::ColorType::Multiband { bit_depth: 8, num_samples: 4 } => 4,
        other => return Err(Error(format!("{}: unsupported pixels {other:?}", path.display()))),
    };
    let alpha = matches!(tiff.colortype(), Ok(tiff::ColorType::RGBA(_)));
    let luma = matches!(tiff.colortype(), Ok(tiff::ColorType::YCbCr(_)));
    let grid = Chunks { x, y, width, height, w, h };
    let chunks = grid.touching(wanted);
    // A few at a time: a whole sheet is 300 MB.
    for some in chunks.chunks(256) {
        let parts = some.par_iter().map_init(|| open(path), |tiff, &i| {
            let tiff = tiff.as_mut().map_err(|e| Error(e.0.clone()))?;
            let DecodingResult::U8(mut data) = tiff.read_chunk(i).map_err(Error::at(path))? else {
                return Err(Error(format!("{}: unsupported pixels", path.display())));
            };
            if luma { data.chunks_exact_mut(3).for_each(|p| p.copy_from_slice(&rgb([p[0], p[1], p[2]]))); }
            let width = tiff.chunk_data_dimensions(i).0 as usize;
            let (x, y) = grid.corner(i);
            Ok(Part { x, y, width, stride: width * channels, channels, alpha, data })
        }).collect::<Result<Vec<_>, _>>()?;
        parts.into_iter().for_each(&mut *put);
    }
    Ok(())
}

/// From JPEG's full range YCbCr.
fn rgb([y, cb, cr]: [u8; 3]) -> [u8; 3] {
    let (y, cb, cr) = (f32::from(y), f32::from(cb) - 128., f32::from(cr) - 128.);
    [y + 1.402 * cr, y - 0.344_136 * cb - 0.714_136 * cr, y + 1.772 * cb].map(|v| v.round() as u8)
}

/// A whole PNG or JPEG. None for a single colour: services answer that way
/// where they have nothing.
fn image(path: &Path, x: i64, y: i64, side: i64) -> Result<Option<Part>, Error> {
    let bytes = std::fs::read(path).map_err(Error::at(path))?;
    let (size, channels, alpha, data) = if bytes.starts_with(b"\x89PNG") {
        let mut decoder = png::Decoder::new(std::io::Cursor::new(&bytes));
        decoder.set_transformations(png::Transformations::normalize_to_color8());
        let mut reader = decoder.read_info().map_err(Error::at(path))?;
        let mut data = vec![0; reader.output_buffer_size().ok_or_else(|| Error(format!("{}: too large", path.display())))?];
        let info = reader.next_frame(&mut data).map_err(Error::at(path))?;
        let alpha = info.color_type == png::ColorType::Rgba;
        if !alpha && info.color_type != png::ColorType::Rgb { return Ok(None); }
        ((info.width as usize, info.height as usize), info.color_type.samples(), alpha, data)
    } else {
        let mut decoder = zune_jpeg::JpegDecoder::new(zune_jpeg::zune_core::bytestream::ZCursor::new(&bytes));
        let data = decoder.decode().map_err(Error::at(path))?;
        (decoder.dimensions().unwrap_or_default(), 3, false, data)
    };
    if size != (side as usize, side as usize) || data.len() != size.0 * size.1 * channels {
        return Err(Error(format!("{}: unexpected image size", path.display())));
    }
    if data.chunks_exact(channels).all(|c| c == &data[..channels]) { return Ok(None); }
    Ok(Some(Part { x, y, width: size.0, stride: size.0 * channels, channels, alpha, data }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use tiff::encoder::{colortype, Compression, TiffEncoder};

    const UNIT: TileId = TileId { z: 14, x: 8580, y: 5737 };

    #[test]
    fn wide_plazas_load_the_outer_lanes() {
        let frame = Frame::new(UNIT);
        let mut way = Feature {
            id: Default::default(), source: 0, evidence: map_core::Evidence::Mapped,
            tags: map_core::Tags::from([("highway".into(), "motorway_link".into())]),
            geometry: Geometry::Line(vec![(1, -100. * P::X), (2, 100. * P::X)]),
        };
        let coverage = |f| roads(&frame, &[f], None);
        assert!(coverage(way.clone()).iter().all(|&(_, r)| r == 16.));
        way.tags.insert("lanes".into(), "22".into());
        assert!(coverage(way.clone()).iter().all(|&(_, r)| r >= 60.));
        way.tags.insert("width".into(), "112 m".into());
        assert!(coverage(way.clone()).iter().all(|&(_, r)| r >= 61.));
        way.geometry = Geometry::Point(P::ZERO);
        way.tags = map_core::Tags::from([("barrier".into(), "toll_booth".into())]);
        let corner = P::new(66., 55.);
        assert!(coverage(way).iter().any(|&(p, r)| p.distance(corner) <= r));
    }

    #[test]
    fn plaza_requests_keep_both_approaches_and_skip_unrelated_roads() {
        let frame = Frame::new(UNIT);
        let mut gate = Feature {
            id: Default::default(), source: 0, evidence: map_core::Evidence::Mapped,
            tags: map_core::Tags::from([("barrier".into(), "toll_booth".into())]),
            geometry: Geometry::Point(P::ZERO),
        };
        let (lat, lon) = frame.unproject(P::ZERO);
        let area = crate::PlazaBounds::All([lon - 0.001, lat - 0.001, lon + 0.001, lat + 0.001]);
        let mut features = map_core::fixture::town().features;
        features.push(gate.clone());
        gate.geometry = Geometry::Point(P::X * 120.);
        features.push(gate.clone());
        gate.geometry = Geometry::Point(P::Y * 40.);
        gate.tags.insert("location".into(), "underground".into());
        features.push(gate);
        assert_eq!(roads(&frame, &features, Some(&area)), [(P::ZERO, 96.)]);
    }

    #[test]
    fn two_plazas_in_one_sheet_can_use_different_providers() {
        let frame = Frame::new(UNIT);
        let (lat, lon) = frame.unproject(P::ZERO);
        let areas = crate::PlazaBounds::BySource(BTreeMap::from([
            ("swissimage".into(), [lon - 0.01, lat - 0.01, lon, lat + 0.01]),
            ("lombardy".into(), [lon, lat - 0.01, lon + 0.01, lat + 0.01]),
        ]));
        let targets = [(-P::X * 160., 96.), (P::X * 160., 96.)];
        for (i, name) in ["swissimage", "lombardy"].into_iter().enumerate() {
            let provider = Provider::named(name).unwrap().scoped(Some(&areas));
            let blocks = provider.blocks(&frame, &targets);
            assert!(!blocks.is_empty());
            assert_eq!(provider.blocks(&frame, &[targets[i]]), blocks);
            assert!(provider.blocks(&frame, &[targets[1 - i]]).is_empty());
        }
    }

    #[test]
    fn places_pixels_to_a_centimetre() {
        let frame = Frame::new(UNIT);
        for id in ["swissimage", "lombardy", "bolzano-2023", "lazio-2020", "campania-2020", "france", "slovenia", "slovenia-2023"] {
            let provider = Provider::named(id).unwrap();
            let placed = placed(&provider, &frame);
            let reach = frame.side / 2. + MARGIN;
            for p in [P::splat(reach), P::new(-reach, reach), P::new(reach / 3., -reach)] {
                let off = provider.pixel(&frame, p).distance(placed.pixel(p)) * provider.step;
                assert!(off < 0.01, "{id}: {off}");
            }
        }
    }

    #[test]
    fn converts_colours() {
        assert_eq!([[76, 85, 255], [150, 44, 21], [128, 128, 128], [255, 128, 128]].map(rgb), [[254, 0, 0], [0, 255, 1], [128; 3], [255; 3]]);
    }

    #[test]
    fn reads_the_catalogue() {
        let swiss = Provider::named("swissimage").unwrap();
        assert_eq!(swiss.name((2683, -1248)), "2683_1247");
        let entry = Entry { sha256: String::new(), bytes: 0, url: String::new() };
        let files = Files::from([("photo/swissimage/8580-5737/2683_1247_2024_abc.tif".into(), entry)]);
        assert!(swiss.sheets(&files, TileId { x: 8581, ..UNIT }).is_empty());
        assert_eq!(swiss.sheets(&files, UNIT).into_keys().collect::<Vec<_>>(), [(2683, -1248)]);
    }

    #[test]
    fn thins_a_tiff() {
        // One directory, three tiles.
        let entry = |tag: u16, at: u32| [&tag.to_le_bytes()[..], &4_u16.to_le_bytes(), &3_u32.to_le_bytes(), &at.to_le_bytes()].concat();
        let longs = |v: [u32; 3]| v.map(u32::to_le_bytes).concat();
        let tiff = [b"II*\0".to_vec(), vec![8, 0, 0, 0, 2, 0], entry(324, 38), entry(325, 50), vec![0; 4], longs([62, 64, 67]), longs([2, 3, 1]), b"aabbbc".to_vec()].concat();
        let part = thin(&tiff, &[1]).unwrap();
        assert_eq!(part, [&tiff[..38], &longs([0, 62, 0]), &longs([0, 3, 0]), b"bbb"].concat());
        assert_eq!(thin(&tiff, &[3]), None);
        assert_eq!(thin(b"MM\0*", &[]), None);
    }

    /// A GeoTIFF from its file to a colour at a place, and a PNG in its gap.
    #[test]
    fn loads_blocks_near_roads() {
        let temp = crate::cache::tests::Temp::new("photo");
        let frame = Frame::new(UNIT);
        let (lat, lon) = frame.unproject(P::ZERO);
        let [e, n] = Crs::Lv95.project(lat, lon).map(f64::round);
        let (width, height) = (700_u32, 600_u32);
        let path = temp.0.join("town.tif");
        let mut tiff = TiffEncoder::new(std::fs::File::create(&path).unwrap()).unwrap().with_compression(Compression::Deflate(Default::default()));
        let mut image = tiff.new_image::<colortype::RGB8>(width, height).unwrap();
        image.encoder().write_tag(Tag::ModelPixelScaleTag, &[0.2, 0.2, 0.][..]).unwrap();
        // The corner is 60 m west and north of the unit's middle.
        image.encoder().write_tag(Tag::ModelTiepointTag, &[0., 0., 0., e - 60., n + 60., 0.][..]).unwrap();
        image.encoder().write_tag(Tag::GeoKeyDirectoryTag, &[1_u16, 1, 0, 1, 3072, 0, 1, 2056][..]).unwrap();
        // Black on the right.
        let pixels: Vec<u8> = (0..width * height).flat_map(|i| {
            let (x, y) = (i % width, i / width);
            if x < 500 { [(x / 4) as u8 + 1, (y / 4) as u8 + 1, 77] } else { [0; 3] }
        }).collect();
        image.write_data(&pixels).unwrap();
        let file = LocalFile { path, credit: "a".into(), license: "b".into() };
        let store = Store::new(&temp.0);
        assert_eq!(adopt(&store, &file, "photo").unwrap().id, "town");
        let files = store.files();
        let provider = Provider::local(&temp.0, &file).unwrap();
        let roads = [(P::new(-40., 0.), 15.), (P::new(35., 0.), 15.)];
        let photo = load(&temp.0, &files, &frame, &roads, &[(3, provider.clone())]).unwrap().unwrap();
        assert_eq!(photo.source, 3);
        assert!((photo.resolution - 0.2).abs() < 0.001);
        let p = P::new(-40., 0.);
        let q = { let (lat, lon) = frame.unproject(p); Crs::Lv95.project(lat, lon) };
        let expected = [(q[0] - e + 60.) / 0.8 + 1., (n + 60. - q[1]) / 0.8 + 1.];
        let found = photo.at(p).unwrap();
        assert!((f64::from(found[0]) - expected[0]).abs() < 1. && (f64::from(found[1]) - expected[1]).abs() < 1., "{found:?} {expected:?}");
        assert_eq!(found[2], 77.);
        assert_eq!(photo.at(P::new(50., 0.)), None);
        assert_eq!(uncovered(&temp.0, &files, &frame, &roads, &[(3, provider)]).unwrap(), [(P::new(35., 0.), 15.)]);
    }
}
