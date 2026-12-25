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
    Mansard,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Use {
    #[default]
    Unknown,
    House,
    Apartments,
    Commercial,
    Industrial,
    /// On a farm, mostly timber.
    Barn,
    /// A roof without walls.
    Canopy,
    /// One low storey: a garage, a kiosk.
    Shed,
}

/// How far to trust a building's height.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Height {
    /// Mapped or surveyed, or from the mapped floors.
    #[default]
    Mapped,
    /// Read off aerial photos by a model, and often too low
    /// (render/layers/buildings_mesh/storeys.rs).
    Estimated,
    /// The source had no individual height or usable floor count.
    Missing,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Design {
    pub usage: Use,
    pub roof: Roof,
    /// Ridge runs parallel to the shorter walls.
    pub across: bool,
    pub rise: f32,
    pub roof_colour: Option<[u8; 3]>,
    pub floors: u8,
    pub height: Height,
    /// What the model says, metres, also beside a storey count. 0 without.
    pub model: f32,
}

/// A tint for the renderer's palette when the map names only a material.
fn material(name: &[u8]) -> Option<[u8; 3]> {
    Some(match name {
        b"brick" => [157, 78, 56],
        b"wood" => [146, 105, 73],
        b"concrete" => [170, 168, 161],
        b"glass" => [116, 147, 166],
        b"slate" => [75, 81, 90],
        b"copper" => [97, 146, 130],
        b"roof_tiles" => [163, 87, 60],
        _ => return None,
    })
}

#[derive(Default)]
struct Properties<'a> {
    id: Option<&'a [u8]>,
    parent: Option<&'a [u8]>,
    height: Option<f32>,
    sources: &'a [u8],
    base: Option<f32>,
    bottom: u8,
    /// By the broad `subtype`, for lack of a class.
    broad: Use,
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
            (b"sources", Value::Text(t)) => self.sources = t,
            (b"min_height", Value::Number(n)) if n.is_finite() => self.base = Some(n as f32),
            (b"num_floors", Value::Number(n)) => self.design.floors = n as u8,
            (b"min_floor", Value::Number(n)) => self.bottom = n as u8,
            (b"roof_height", Value::Number(n)) if n.is_finite() => self.design.rise = (n as f32).clamp(0., 24.),
            (b"facade_color", Value::Text(t)) => self.walls = colour(t).or(self.walls),
            (b"roof_color", Value::Text(t)) => self.design.roof_colour = colour(t).or(self.design.roof_colour),
            (b"facade_material", Value::Text(t)) if self.walls.is_none() => self.walls = material(t),
            (b"roof_material", Value::Text(t)) if self.design.roof_colour.is_none() => self.design.roof_colour = material(t),
            (b"roof_orientation", Value::Text(t)) => self.design.across = t == b"across",
            (b"roof_shape", Value::Text(t)) => {
                self.design.roof = match t {
                    b"gabled" | b"gambrel" => Roof::Gable,
                    b"hipped" | b"half-hipped" | b"pyramidal" => Roof::Hip,
                    b"flat" => Roof::Flat,
                    b"mansard" => Roof::Mansard,
                    _ => Roof::Unknown,
                }
            }
            (b"class", Value::Text(t)) => {
                self.design.usage = match t {
                    b"house" | b"detached" | b"semidetached_house" | b"terrace" | b"bungalow" => Use::House,
                    b"apartments" | b"residential" | b"hotel" | b"dormitory" => Use::Apartments,
                    b"office" | b"commercial" | b"retail" | b"supermarket" => Use::Commercial,
                    b"industrial" | b"warehouse" | b"hangar" | b"factory" | b"manufacture" => Use::Industrial,
                    b"barn" | b"stable" | b"cowshed" | b"farm_auxiliary" | b"sty" => Use::Barn,
                    b"roof" | b"carport" => Use::Canopy,
                    b"garage" | b"garages" | b"shed" | b"outbuilding" | b"kiosk" | b"greenhouse" => Use::Shed,
                    _ => Use::Unknown,
                };
            }
            (b"subtype", Value::Text(t)) => {
                self.broad = match t {
                    b"commercial" | b"education" | b"medical" | b"civic" | b"entertainment" | b"transportation" => Use::Commercial,
                    b"industrial" => Use::Industrial,
                    b"agricultural" => Use::Barn,
                    b"outbuilding" => Use::Shed,
                    _ => Use::Unknown,
                }
            }
            _ => {}
        }
    }

    fn dimensions(&self) -> (f32, f32) {
        let base = self.base.unwrap_or(f32::from(self.bottom) * 3.).clamp(0., MAX_HEIGHT);
        let top = self.height.unwrap_or_else(|| {
            if self.design.floors == 0 { return base + DEFAULT_HEIGHT; }
            // Measured, the ground floor and the roof add this to the storeys.
            let floors = f32::from(self.design.floors);
            floors * 3.1 + if self.design.rise > 0. { self.design.rise } else { 1.2 * floors.min(2.) }
        });
        (top.min(MAX_HEIGHT), base)
    }
}

/// Whether `sources`, a list of JSON objects, credits the height to
/// Microsoft's model. `@height_source` names OpenStreetMap even then. An
/// outline of the model's own has no credit for its height.
fn estimated(sources: &[u8]) -> bool {
    let has = |object: &[u8], text: &[u8]| object.windows(text.len()).any(|w| w == text);
    let credit = |o: &&[u8]| has(o, b"/properties/height");
    let objects = || sources.split(|&b| b == b'}');
    objects().find(credit).or_else(|| objects().next()).is_some_and(|o| has(o, b"Microsoft ML"))
}

pub fn buildings(tile: &[u8]) -> Result<Buildings> {
    let mut out = Buildings::default();
    let parts = layer(tile, b"building_part")?;
    // A clipped tile can include a parent but none of its parts. Only
    // suppress the parent if this tile actually drew one of its children.
    let mut children = std::collections::HashMap::<_, Vec<usize>>::new();
    for layer in [parts, layer(tile, LAYER)?].into_iter().flatten() {
        for &f in &layer.features {
            let (kind, tags, geom) = feature(f)?;
            if kind != 3 {
                continue;
            }
            let mut p = Properties::default();
            layer.tags(tags, |k, v| p.read(k, v))?;
            if p.underground { continue; }
            if p.design.usage == Use::Unknown { p.design.usage = p.broad; }
            if let Some(parts) = p.id.filter(|_| p.parts).and_then(|id| children.get_mut(id)) {
                // The outline often carries the only class for a whole
                // complex. Each wing keeps its own dimensions and roof shape.
                for i in parts.drain(..) {
                    let part = &mut out.footprints[i];
                    if part.design.usage == Use::Unknown { part.design.usage = p.design.usage; }
                    part.colour = part.colour.or(p.walls);
                    part.design.roof_colour = part.design.roof_colour.or(p.design.roof_colour);
                }
                continue;
            }
            if let Some(model) = p.height.filter(|_| estimated(p.sources)) {
                (p.design.height, p.design.model) = (Height::Estimated, model);
                // Counted floors tell more.
                if p.design.floors > 0 { (p.height, p.design.height) = (None, Height::Mapped); }
            }
            let (height, base) = p.dimensions();
            if height <= base {
                continue;
            }
            let start = out.footprints.len();
            geometry(&mut out, geom, layer.scale, (height, base, p.walls))?;
            if let Some(id) = p.parent.filter(|_| out.footprints.len() > start) {
                children.entry(id).or_default().extend(start..out.footprints.len());
            }
            p.design.floors = p.design.floors.saturating_sub(p.bottom);
            if p.height.is_none() && p.design.floors == 0 { p.design.height = Height::Missing; }
            for footprint in &mut out.footprints[start..] {
                footprint.design = p.design;
            }
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn explicit_colours_win_over_materials_in_either_order() {
        let mut p = Properties::default();
        p.read(b"facade_material", Value::Text(b"brick"));
        p.read(b"roof_material", Value::Text(b"slate"));
        assert_eq!((p.walls, p.design.roof_colour), (Some([157, 78, 56]), Some([75, 81, 90])));
        p.read(b"facade_color", Value::Text(b"#ccddee"));
        p.read(b"roof_color", Value::Text(b"#abc123"));
        p.read(b"roof_material", Value::Text(b"copper"));
        assert_eq!((p.walls, p.design.roof_colour), (Some([204, 221, 238]), Some([171, 193, 35])));
    }

    #[test]
    fn roofs_and_carports_have_no_walls() {
        for (class, usage) in [(&b"roof"[..], Use::Canopy), (b"carport", Use::Canopy), (b"garage", Use::Shed), (b"church", Use::Unknown)] {
            let mut p = Properties::default();
            p.read(b"class", Value::Text(class));
            assert_eq!(p.design.usage, usage);
        }
    }

    #[test]
    fn storeys_come_with_a_roof_and_a_class_alone_gives_no_height() {
        let mut p = Properties::default();
        p.read(b"class", Value::Text(b"apartments"));
        assert_eq!(p.dimensions(), (DEFAULT_HEIGHT, 0.));
        p.read(b"num_floors", Value::Number(6.));
        assert!((p.dimensions().0 - 21.).abs() < 0.01);
        p.read(b"roof_height", Value::Number(1.));
        assert!((p.dimensions().0 - 19.6).abs() < 0.01);
    }

    #[test]
    fn only_a_height_from_the_model_counts_as_an_estimate() {
        let osm = r#"[{"dataset":"OpenStreetMap","property":""}"#;
        let model = r#"{"property":"/properties/height","dataset":"Microsoft ML Buildings","confidence":0.97}]"#;
        assert!(estimated(format!("{osm},{model}").as_bytes()));
        // Both from the model, which says so once.
        assert!(estimated(br#"[{"dataset":"Microsoft ML Buildings","property":""}]"#));
        // An outline from the model, and a height from a survey.
        let outline = r#"[{"dataset":"Microsoft ML Buildings","property":""},{"dataset":"USGS Lidar","property":"/properties/height"}]"#;
        assert!(!estimated(outline.as_bytes()) && !estimated(format!("{osm}]").as_bytes()) && !estimated(b""));
    }
}
