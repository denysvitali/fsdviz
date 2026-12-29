//! Columns of differences, and meshes in the renderer's units.
use crate::object::Error;
use crate::proto::{Instances, Line, Material, Mesh, Model, Run};

/// Each value minus the one before. Wraps, as does [`sums`].
pub fn differences(values: impl IntoIterator<Item = i32>) -> Vec<i32> {
    let mut last = 0i32;
    values.into_iter().map(|v| v.wrapping_sub(std::mem::replace(&mut last, v))).collect()
}

pub fn sums(column: &[i32]) -> impl Iterator<Item = i32> + '_ {
    column.iter().scan(0i32, |at, d| {
        *at = at.wrapping_add(*d);
        Some(*at)
    })
}

impl Line {
    pub fn new(points: impl IntoIterator<Item = [i32; 2]>) -> Self {
        let (x, y): (Vec<_>, Vec<_>) = points.into_iter().map(|[x, y]| (x, y)).unzip();
        Self { x: differences(x), y: differences(y) }
    }

    pub fn points(&self) -> impl Iterator<Item = [i32; 2]> + '_ {
        sums(&self.x).zip(sums(&self.y)).map(|(x, y)| [x, y])
    }
}

/// One vertex in tile units: x and y in 1/65536 of the tile, h in millimetres
/// above the tile's base.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Vertex {
    pub at: [i32; 3],
    /// Centimetres along and up a facade, or above the foot and total
    /// height for a modelled wall. Water and beach sand store proximity to the bank
    /// in per cent in u. In a marked pool use 8192 per half-length and
    /// 512 per lane. Pitch markings carry distance across the stripe
    /// (256 per half-width) and its sRGB colour. Open meshes use 64 per
    /// thread spacing in both directions. Pavers and embossed metal use
    /// 256 per metre along the site or model axes. Zeroes when unused.
    pub uv: [i32; 2],
}

/// A mesh before encoding and after decoding.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Triangles {
    pub vertices: Vec<Vertex>,
    pub indices: Vec<u32>,
    pub runs: Vec<Run>,
}

impl Triangles {
    pub fn encode(&self, material: Material) -> Mesh {
        let column = |f: fn(&Vertex) -> i32| differences(self.vertices.iter().map(f));
        let mapped = match material {
            Material::Facade | Material::Translucent => true,
            Material::Water | Material::Sand | Material::Wall | Material::Pitch | Material::Paving | Material::Metal => {
                self.vertices.iter().any(|v| v.uv != [0; 2])
            }
            _ => false,
        };
        Mesh {
            material: material as i32,
            x: column(|v| v.at[0]),
            y: column(|v| v.at[1]),
            h: column(|v| v.at[2]),
            indices: differences(self.indices.iter().map(|&i| i as i32)),
            runs: self.runs.clone(),
            u: if mapped { column(|v| v.uv[0]) } else { vec![] },
            v: if mapped { column(|v| v.uv[1]) } else { vec![] },
        }
    }
}

impl Mesh {
    /// Unknown materials draw as unclassified land rather than not at all.
    pub fn kind(&self) -> Material {
        match self.material() {
            Material::Unspecified => Material::Land,
            m => m,
        }
    }

    pub fn decode(&self) -> Result<Triangles, Error> {
        let n = self.x.len();
        let mapped = !self.u.is_empty();
        if self.y.len() != n || self.h.len() != n || mapped && (self.u.len() != n || self.v.len() != n) || !mapped && !self.v.is_empty() {
            return Err(Error::Content("mesh columns"));
        }
        if self.runs.iter().map(|r| u64::from(r.vertices)).sum::<u64>() != n as u64 {
            return Err(Error::Content("mesh runs"));
        }
        let mut uv = sums(&self.u).zip(sums(&self.v)).map(|(u, v)| [u, v]);
        let vertices = sums(&self.x).zip(sums(&self.y)).zip(sums(&self.h))
            .map(|((x, y), h)| Vertex { at: [x, y, h], uv: uv.next().unwrap_or_default() }).collect();
        let indices: Vec<u32> = sums(&self.indices).map(|i| i as u32).collect();
        if !indices.len().is_multiple_of(3) || indices.iter().any(|&i| i as usize >= n) {
            return Err(Error::Content("mesh indices"));
        }
        Ok(Triangles { vertices, indices, runs: self.runs.clone() })
    }
}

/// A copy of a model, in the same units as [`Vertex`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Copy {
    pub at: [i32; 3],
    /// Clockwise from north, milliradians.
    pub yaw: i32,
    /// Millimetres.
    pub height: i32,
    pub width: i32,
    /// Up to the leaves of an umbrella-shaped tree, else 0.
    pub crown: i32,
}

impl Instances {
    pub fn new(model: Model, copies: &[Copy]) -> Self {
        let column = |f: fn(&Copy) -> i32| differences(copies.iter().map(f));
        Self {
            model: model as i32,
            x: column(|c| c.at[0]),
            y: column(|c| c.at[1]),
            h: column(|c| c.at[2]),
            yaw: column(|c| c.yaw),
            height: column(|c| c.height),
            width: column(|c| c.width),
            crown: if copies.iter().any(|c| c.crown != 0) { column(|c| c.crown) } else { vec![] },
        }
    }

    pub fn decode(&self) -> Result<Vec<Copy>, Error> {
        let n = self.x.len();
        if [&self.y, &self.h, &self.yaw, &self.height, &self.width].iter().any(|c| c.len() != n) || !self.crown.is_empty() && self.crown.len() != n {
            return Err(Error::Content("instance columns"));
        }
        Ok(sums(&self.x).zip(sums(&self.y)).zip(sums(&self.h)).zip(sums(&self.yaw)).zip(sums(&self.height)).zip(sums(&self.width))
            .zip(sums(&self.crown).chain(std::iter::repeat(0)))
            .map(|((((((x, y), h), yaw), height), width), crown)| Copy { at: [x, y, h], yaw, height, width, crown }).collect())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn quad() -> Triangles {
        let v = |x, y, h, u| Vertex { at: [x, y, h], uv: [u, h / 10] };
        Triangles {
            vertices: vec![v(-40, 70_000, 0, 0), v(-40, 70_000, 9000, 0), v(300, 12, 9000, 500), v(300, 12, 0, 500)],
            indices: vec![0, 1, 2, 0, 2, 3],
            runs: vec![Run { vertices: 4, rgb: 0xc0b0a0, ..Default::default() }],
        }
    }

    #[test]
    fn meshes_round_trip() {
        assert_eq!(quad().encode(Material::Facade).decode(), Ok(quad()));
        assert_eq!(quad().encode(Material::Wall).decode(), Ok(quad()));
        let plain = quad().encode(Material::Asphalt);
        assert!(plain.u.is_empty());
        assert_eq!(plain.decode().unwrap().vertices[2].at, [300, 12, 9000]);
    }

    #[test]
    fn local_patterns_keep_both_columns_only_on_tiles_using_them() {
        use crate::proto::Finish;
        for (material, finish) in [
            (Material::Metal, Finish::Tread), (Material::Metal, Finish::Ribbed), (Material::Paving, Finish::Herringbone),
            (Material::Paving, Finish::ExposedAggregate), (Material::Paving, Finish::Setts),
        ] {
            let mut mesh = quad();
            for v in &mut mesh.vertices { v.uv = [0; 2]; }
            assert!(mesh.encode(material).u.is_empty());
            mesh.vertices[1].uv = [-244, 0];
            mesh.runs[0].finish = finish as i32;
            assert_eq!(mesh.encode(material).decode(), Ok(mesh));
        }
    }

    #[test]
    fn marked_water_keeps_signed_lane_coordinates_and_count() {
        let mut course = quad();
        course.vertices[0].uv = [-8192, -2];
        course.vertices[2].uv = [8192, 8 * 512];
        course.runs[0].pool_lanes = 8;
        assert_eq!(course.encode(Material::Water).decode(), Ok(course));
    }

    #[test]
    fn broken_meshes_are_refused() {
        type Damage = fn(&mut Mesh);
        for damage in [
            (|m| m.x.push(1)) as Damage, |m| m.u.truncate(2), |m| m.v.clear(), |m| m.indices[4] = 99,
            |m| m.indices[0] = -1, |m| m.indices.truncate(4), |m| m.runs[0].vertices = 5, |m| m.runs.clear(),
        ] {
            let mut mesh = quad().encode(Material::Facade);
            damage(&mut mesh);
            assert!(mesh.decode().is_err());
        }
    }

    #[test]
    fn copies_and_lines_round_trip() {
        let copies = [Copy { at: [5, 9, -20], yaw: -1571, height: 8000, width: 5000, crown: 4100 }, Copy { at: [i32::MAX, i32::MIN, 0], yaw: 0, height: 1, width: 1, crown: 0 }];
        assert_eq!(Instances::new(Model::Lamp, &copies).decode().unwrap(), copies);
        let plain = Instances::new(Model::Lamp, &copies[1..]);
        assert!(plain.crown.is_empty() && plain.decode().unwrap() == copies[1..]);
        let points = [[0, 0], [262_144, -4], [7, 7]];
        assert_eq!(Line::new(points).points().collect::<Vec<_>>(), points);
    }
}
