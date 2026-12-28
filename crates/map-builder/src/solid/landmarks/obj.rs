//! Deliberately small Wavefront subset for checked-in models. Reject
//! unsupported records instead of quietly dropping faces or materials.
use super::{Material, Model, Paint, P, V};
use map_format::proto::Finish;

pub(super) struct Geometry {
    vertices: Vec<V>,
    faces: Vec<([usize; 3], Paint)>,
    shell: usize,
}

impl Geometry {
    pub fn read(text: &str) -> Result<Self, usize> {
        let mut vertices = vec![];
        let mut faces = vec![];
        let mut shell = None;
        let mut finish = None;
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
                "usemtl" => {
                    let (name, rgb) = next()?.split_once('_').ok_or(n)?;
                    let (kind, surface) = match name {
                        "timber" => (Material::Wall, Finish::Timber),
                        "formwork" => (Material::Wall, Finish::BoardFormed),
                        "lamp" => (Material::Wall, Finish::Luminaire),
                        "wall" => (Material::Wall, Finish::Unspecified),
                        "roof" => (Material::RoofFlat, Finish::Unspecified),
                        "metal" => (Material::Metal, Finish::Unspecified),
                        "stone" => (Material::Concrete, Finish::Unspecified),
                        "tiles" => (Material::RoofTile, Finish::Unspecified),
                        "ashlar" => (Material::Wall, Finish::Ashlar),
                        "glass" => (Material::Wall, Finish::Glass),
                        "marble" => (Material::Wall, Finish::Marble),
                        "frosted" => (Material::Wall, Finish::Frosted),
                        _ => return Err(n),
                    };
                    if rgb.len() != 6 { return Err(n); }
                    finish = Some((kind, u32::from_str_radix(rgb, 16).map_err(|_| n)?, surface));
                }
                "f" => {
                    let mut index = || next()?.parse::<usize>().ok().filter(|i| (1..=vertices.len()).contains(i)).map(|i| i - 1).ok_or(n);
                    let [a, b, c] = [index()?, index()?, index()?];
                    if a == b || a == c || b == c { return Err(n); }
                    faces.push(([a, b, c], finish.ok_or(n)?));
                }
                "g" if next()? == "detail" && shell.is_none() => shell = Some(faces.len()),
                _ => return Err(n),
            }
            if words.next().is_some() { return Err(n); }
        }
        let shell = shell.unwrap_or(faces.len());
        if shell == 0 { return Err(text.lines().count() + 1); }
        Ok(Self { vertices, faces, shell })
    }

    pub fn bounds(&self) -> [P; 2] {
        self.vertices.iter().fold([P::INFINITY, P::NEG_INFINITY], |[lo, hi], v| [lo.min(v.truncate()), hi.max(v.truncate())])
    }

    /// Allow for eaves. At large complexes OSM may also include
    /// adjoining open areas such as the ends of a station concourse.
    pub fn fits(&self, bounds: [P; 2]) -> bool {
        let model = self.bounds();
        let tolerance = (0.12 * (model[1] - model[0]).max_element()).clamp(2., 20.);
        model.into_iter().zip(bounds).all(|(a, b)| (a - b).abs().max_element() <= tolerance)
    }

    pub fn draw(&self, m: &mut Model<'_>) {
        self.draw_scaled(m, 1.);
    }

    pub fn draw_scaled(&self, m: &mut Model<'_>, scale: f64) {
        let count = if m.part == 0 { self.faces.len() } else { self.shell };
        for &(indices, finish) in &self.faces[..count] { m.face(finish, indices.map(|i| self.vertices[i] * scale)); }
    }
}
