//! Overture Buildings uses metres and separate building_part polygons.
//! Read both layers under the same point and ring budgets as OpenMapTiles.
use super::{colour, feature, geometry, layer, Buildings, Result, Value, DEFAULT_HEIGHT, LAYER, MAX_HEIGHT};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Roof {
    #[default]
    Unknown,
    Flat,
    Hip,
    Gable,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Use {
    #[default]
    Unknown,
    House,
    Apartments,
    Commercial,
    Industrial,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Design {
    pub usage: Use,
    pub roof: Roof,
    pub rise: f32,
    pub roof_colour: Option<[u8; 3]>,
    pub floors: u8,
    /// The source had no individual height or usable floor count.
    pub default_height: bool,
}

#[derive(Default)]
struct Properties<'a> {
    id: Option<&'a [u8]>,
    parent: Option<&'a [u8]>,
    height: Option<f32>,
    base: Option<f32>,
    bottom: u8,
    walls: Option<[u8; 3]>,
    design: Design,
    underground: bool,
    parts: bool,
}

impl<'a> Properties<'a> {
    fn read(&mut self, key: &[u8], value: Value<'a>) {
        match (key, value) {
            (b"id", Value::Text(id)) => self.id = Some(id),
            (b"building_id", Value::Text(id)) => self.parent = Some(id),
            (b"is_underground", Value::Bool(b)) => self.underground = b,
            (b"has_parts", Value::Bool(b)) => self.parts = b,
            (b"height", Value::Number(n)) if n.is_finite() && n > 0. => self.height = Some(n as f32),
            (b"min_height", Value::Number(n)) if n.is_finite() => self.base = Some(n as f32),
            (b"num_floors", Value::Number(n)) => self.design.floors = n as u8,
            (b"min_floor", Value::Number(n)) => self.bottom = n as u8,
            (b"roof_height", Value::Number(n)) if n.is_finite() => self.design.rise = (n as f32).clamp(0., 24.),
            (b"facade_color", Value::Text(t)) => self.walls = colour(t),
            (b"roof_color", Value::Text(t)) => self.design.roof_colour = colour(t),
            (b"roof_shape", Value::Text(t)) => {
                self.design.roof = match t {
                    b"gabled" | b"gambrel" => Roof::Gable,
                    b"hipped" | b"half-hipped" | b"pyramidal" => Roof::Hip,
                    b"flat" => Roof::Flat,
                    _ => Roof::Unknown,
                }
            }
            (b"class", Value::Text(t)) => {
                self.design.usage = match t {
                    b"house" | b"detached" | b"semidetached_house" | b"terrace" | b"bungalow" => Use::House,
                    b"apartments" | b"hotel" | b"dormitory" => Use::Apartments,
                    b"office" | b"commercial" | b"retail" | b"supermarket" => Use::Commercial,
                    b"industrial" | b"warehouse" | b"hangar" | b"factory" => Use::Industrial,
                    _ => Use::Unknown,
                };
            }
            _ => {}
        }
    }

    fn dimensions(&self) -> (f32, f32) {
        let base = self.base.unwrap_or(f32::from(self.bottom) * 3.).clamp(0., MAX_HEIGHT);
        let top = self.height.unwrap_or_else(|| {
            if self.design.floors > 0 {
                return f32::from(self.design.floors) * 3.1 + self.design.rise;
            }
            base + match self.design.usage {
                Use::Apartments => 12.4,
                Use::Commercial => 9.6,
                Use::House => 7.6,
                Use::Industrial => 6.5,
                Use::Unknown => DEFAULT_HEIGHT,
            }
        });
        (top.min(MAX_HEIGHT), base)
    }
}

pub fn buildings(tile: &[u8]) -> Result<Buildings> {
    let mut out = Buildings::default();
    let parts = layer(tile, b"building_part")?;
    // A clipped tile can include a parent but none of its parts. Only
    // suppress the parent if this tile actually drew one of its children.
    let mut parents = std::collections::HashSet::new();
    for layer in [parts, layer(tile, LAYER)?].into_iter().flatten() {
        for &f in &layer.features {
            let (kind, tags, geom) = feature(f)?;
            if kind != 3 {
                continue;
            }
            let mut p = Properties::default();
            layer.tags(tags, |k, v| p.read(k, v))?;
            let (height, base) = p.dimensions();
            if p.underground || height <= base || (p.parts && p.id.is_some_and(|id| parents.contains(id))) {
                continue;
            }
            let start = out.footprints.len();
            geometry(&mut out, geom, layer.scale, (height, base, p.walls))?;
            if let Some(id) = p.parent.filter(|_| out.footprints.len() > start) {
                parents.insert(id);
            }
            p.design.floors = p.design.floors.saturating_sub(p.bottom);
            p.design.default_height = p.height.is_none() && height == DEFAULT_HEIGHT;
            for footprint in &mut out.footprints[start..] {
                footprint.design = p.design;
            }
        }
    }
    Ok(out)
}
