//! Deliberately small Wavefront subset for checked-in models. Reject
//! unsupported records instead of quietly dropping faces or materials.
use super::{Material, Model, Paint, P, V};
use map_format::proto::Finish;

pub(super) struct Geometry {
    vertices: Vec<V>,
    faces: Vec<Face>,
    shell: usize,
}

struct Face {
    indices: [usize; 3],
    paint: Paint,
    uv: [[i32; 2]; 3],
    connected: bool,
}

impl Geometry {
    pub fn read(text: &str) -> Result<Self, usize> {
        let mut vertices = vec![];
        let mut faces = vec![];
        let mut texture = vec![];
        let mut shell = None;
        let mut finish = None;
        let mut smooth = false;
        let mut connected = false;
        for (i, line) in text.lines().enumerate() {
            let n = i + 1;
            let mut words = line.split_ascii_whitespace();
            let Some(record) = words.next() else { continue };
            let mut next = || words.next().ok_or(n);
            match record {
                "#" => continue,
                "v" => {
                    let mut value = || next()?.parse::<f64>().map_err(|_| n);
                    let v = V::new(value()?, value()?, value()?);
                    if !v.is_finite() || v.abs().max_element() > map_core::MARGIN { return Err(n); }
                    vertices.push(v);
                }
                "vt" => {
                    let mut coordinate = || next()?.parse::<f64>().ok().filter(|v| (0.0..=1.0).contains(v))
                        .map(|v| (v * 65535.).round() as i32).ok_or(n);
                    texture.push([coordinate()?, coordinate()?]);
                }
                // A smoothing group shares vertices across adjacent faces.
                // A new statement, material or detail level starts a new patch.
                "s" => {
                    smooth = match next()? {
                        "off" | "0" => false,
                        v => v.parse::<u32>().map_err(|_| n)? != 0,
                    };
                    connected = false;
                }
                "usemtl" => {
                    connected = false;
                    let (name, rgb) = next()?.split_once('_').ok_or(n)?;
                    let (kind, surface) = match name {
                        "timber" => (Material::Wall, Finish::Timber),
                        "wood" => (Material::Wall, Finish::Wood),
                        "boards" => (Material::Wall, Finish::VerticalTimber),
                        "formwork" => (Material::Wall, Finish::BoardFormed),
                        "fabric" => (Material::Wall, Finish::Fabric),
                        "lamp" => (Material::Wall, Finish::Luminaire),
                        "wall" => (Material::Wall, Finish::Unspecified),
                        "riprap" => (Material::Wall, Finish::Riprap),
                        "cascade" => (Material::Translucent, Finish::Cascade),
                        "water" => (Material::Water, Finish::Unspecified),
                        "roof" => (Material::RoofFlat, Finish::Unspecified),
                        "metal" => (Material::Metal, Finish::Unspecified),
                        "tread" => (Material::Metal, Finish::Tread),
                        "ribbed" => (Material::Metal, Finish::Ribbed),
                        "stone" => (Material::Concrete, Finish::Unspecified),
                        "tiles" => (Material::RoofTile, Finish::Unspecified),
                        "ashlar" => (Material::Wall, Finish::Ashlar),
                        "showcase" => (Material::Wall, Finish::Showcase),
                        "backlit" => (Material::Wall, Finish::Backlit),
                        "glass" => (Material::Wall, Finish::Glass),
                        "marble" => (Material::Wall, Finish::Marble),
                        "frosted" => (Material::Wall, Finish::Frosted),
                        _ => return Err(n),
                    };
                    if rgb.len() != 6 { return Err(n); }
                    finish = Some((kind, u32::from_str_radix(rgb, 16).map_err(|_| n)?, surface));
                }
                "f" => {
                    let paint = finish.ok_or(n)?;
                    let index = |s: &str, len: usize| s.parse::<usize>().ok().filter(|i| (1..=len).contains(i)).map(|i| i - 1).ok_or(n);
                    let mut corner = || {
                        let key = next()?;
                        let (position, uv) = if paint.2 == Finish::Showcase {
                            let (v, t) = key.split_once('/').ok_or(n)?;
                            (v, texture[index(t, texture.len())?])
                        } else { (key, [0; 2]) };
                        Ok::<_, usize>((index(position, vertices.len())?, uv))
                    };
                    let corners = [corner()?, corner()?, corner()?];
                    let indices = corners.map(|c| c.0);
                    let [a, b, c] = indices;
                    if a == b || a == c || b == c { return Err(n); }
                    faces.push(Face { indices, paint, uv: corners.map(|c| c.1), connected });
                    connected = smooth;
                }
                "g" if next()? == "detail" && shell.is_none() => {
                    shell = Some(faces.len());
                    connected = false;
                }
                _ => return Err(n),
            }
            if words.next().is_some() { return Err(n); }
        }
        let shell = shell.unwrap_or(faces.len());
        if shell == 0 { return Err(text.lines().count() + 1); }
        Ok(Self { vertices, faces, shell })
    }

    /// Match original paint once so even a two-way swap is well defined.
    pub fn repaint(&mut self, colours: &[super::catalog::Repaint]) -> bool {
        if colours.is_empty() { return true; }
        let mut used = vec![false; colours.len()];
        for face in &mut self.faces {
            if let Some(i) = colours.iter().position(|c| c.source == face.paint.1) {
                face.paint.1 = colours[i].rgb;
                used[i] = true;
            }
        }
        used.into_iter().all(|u| u)
    }

    pub fn bounds(&self) -> [P; 2] {
        self.vertices.iter().fold([P::INFINITY, P::NEG_INFINITY], |[lo, hi], v| [lo.min(v.truncate()), hi.max(v.truncate())])
    }

    /// Allow for eaves. At large complexes OSM may also include
    /// adjoining open areas such as the ends of a station concourse.
    pub fn fits(&self, bounds: [P; 2]) -> Result<(), String> {
        let model = self.bounds();
        let tolerance = (0.12 * (model[1] - model[0]).max_element()).clamp(2., 20.);
        let [low, high] = [model[0] - bounds[0], model[1] - bounds[1]];
        let sides = [("west", -low.x), ("south", -low.y), ("east", high.x), ("north", high.y)];
        let (side, off) = sides.into_iter().max_by(|a, b| a.1.abs().total_cmp(&b.1.abs())).unwrap();
        if off.abs() <= tolerance { return Ok(()); }
        Err(format!("the model ends {:.1} m {} the mapped outline in the {side}, more than the {tolerance:.1} m allowed",
            off.abs(), if off > 0. { "beyond" } else { "short of" }))
    }

    pub fn draw(&self, m: &mut Model<'_>) {
        self.draw_scaled(m, 1.);
    }

    pub fn draw_scaled(&self, m: &mut Model<'_>, scale: f64) {
        let count = if m.part == 0 { self.faces.len() } else { self.shell };
        for face in &self.faces[..count] {
            m.facet(face.paint, face.indices.map(|i| self.vertices[i] * scale), face.connected, face.uv);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn display_coordinates_are_explicit_and_checked_at_the_model() {
        let panel = "v 1 0 0\nv 1 1 0\nv 1 1 1\nvt 0 0\nvt 0.2 0\nvt 0.2 1\nusemtl showcase_aabbbb\n";
        let parse = |face: &str| Geometry::read(&format!("{panel}f {face}"));
        let model = parse("1/1 2/2 3/3").unwrap();
        assert_eq!(model.faces[0].uv, [[0, 0], [13107, 0], [13107, 65535]]);
        for f in ["1 2 3", "1/1 2/0 3/3", "1/1 2/2 3/4", "1/1/1 2/2 3/3"] { assert!(parse(f).is_err()); }
        assert!(Geometry::read(&format!("{panel}f 1/1 2/2 3/3").replace("0.2", "NaN")).is_err());
    }
}
