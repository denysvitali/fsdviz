//! Material parameters and the replay's restyling of the converter's
//! glTF materials (src/components/car/three/materials.ts `restyle` and
//! the replay tweaks in models.ts `egoModel`). Pure, tested natively.
use crate::render::light::linear;
use bytemuck::{Pod, Zeroable};

const EXTERIOR_GLASS_ORDER: u8 = 22;

/// What a GLB material depicts: `extras.role` from the converter, else
/// guessed from the name like materials.ts `guessRole`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    Paint,
    Glass,
    Light,
    Wheel,
    Tyre,
    Brake,
    Chrome,
    Interior,
    Trim,
    /// A whole textured vehicle (scripts/models.mjs). A mask holds paint
    /// coverage in R, glass in G and lamps in B.
    Shell,
    /// The baked contact shadow quad under each model.
    Ground,
    Other,
}

impl Role {
    pub fn from_extras(role: Option<&str>, name: &str) -> Role {
        match role {
            Some("paint") => Role::Paint,
            Some("glass") => Role::Glass,
            Some("light") => Role::Light,
            Some("wheel") => Role::Wheel,
            Some("tyre") => Role::Tyre,
            Some("brake") => Role::Brake,
            Some("chrome") => Role::Chrome,
            Some("interior") => Role::Interior,
            Some("trim") => Role::Trim,
            Some("shell") => Role::Shell,
            Some("ground") => Role::Ground,
            Some(_) => Role::Other,
            None => {
                let n = name.to_ascii_lowercase();
                if n.contains("paint") || (n.contains("exterior") && !n.contains("exterior_fade")) {
                    Role::Paint
                } else if n.contains("glass") || n.contains("window") {
                    Role::Glass
                } else if ["light", "lamp", "drl", "illumination"].iter().any(|k| n.contains(k)) {
                    Role::Light
                } else if ["tire", "tyre", "rubber"].iter().any(|k| n.contains(k)) {
                    Role::Tyre
                } else if n.starts_with("ground_plane") || n == "groundplane" {
                    Role::Ground
                } else {
                    Role::Other
                }
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Alpha {
    Opaque,
    /// Alpha blended, no depth writes, drawn after opaque in `order`.
    Blend,
    /// Depth-tested decals that need layer ordering but no sorting
    /// within a layer, e.g. dark contact patches and body-mounted trim.
    Batched,
}

/// Lamp guides in local model metres. Matches `Lamp` in scene.wgsl.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Pod, Zeroable)]
pub struct Lamp {
    pub surface: u32,
    pub design: u32,
    pub front_y: f32,
    pub rear_y: f32,
    pub rear_x: [f32; 2],
    pub repeater_zy: [f32; 2],
    pub projectors: [[f32; 2]; 2],
}

impl Lamp {
    pub const REFLECTOR: u32 = 1;
    pub const GLASS: u32 = 2;
    pub const HOUSING: u32 = 3;
    pub const SHELL: u32 = 4;
    pub const DIFFUSER: u32 = 5;
    pub const SIGNAL: u32 = 6;
    pub const FOOTPRINT: u32 = 7;
    pub const SIGN: u32 = 8;
    pub const SURFACE_PAINT: u32 = 9;
    /// Outer cabin glass of the 3: carries the stop lamp's glow.
    pub const WINDOW: u32 = 10;
    /// The first instance channel marks a measured roadside face.
    pub const ROADSIDE: u32 = 11;
}

/// A material as the renderer draws it (linear colours).
#[derive(Clone, Debug, PartialEq)]
pub struct MaterialParams {
    pub name: String,
    pub lamp: Lamp,
    pub role: Role,
    pub base: [f32; 4],
    pub metallic: f32,
    pub roughness: f32,
    /// Ambient occlusion from the ORM texture's red channel (0 = none).
    pub occlusion: f32,
    /// Multiply metallic/roughness by the ORM texture's blue/green.
    pub orm_pbr: bool,
    /// Sky reflection scale (three.js envMapIntensity).
    pub env: f32,
    /// Extra glossy coat (paint).
    pub clearcoat: f32,
    pub unlit: bool,
    pub alpha: Alpha,
    pub double_sided: bool,
    /// Takes the instance colour (track finishes) when the instance has one.
    /// Paint and shells.
    pub paint: bool,
    /// Draw order among transparent materials (three.js renderOrder × 10).
    pub order: u8,
    /// Whether the geometry casts sun shadows, including fading roadside strips.
    pub casts_shadow: bool,
    /// Image indices in the model: base colour (sRGB) and ORM (linear).
    pub base_texture: Option<usize>,
    pub orm_texture: Option<usize>,
}

impl Default for MaterialParams {
    fn default() -> MaterialParams {
        MaterialParams {
            name: String::new(),
            lamp: Lamp::default(),
            role: Role::Other,
            base: [1.0; 4],
            metallic: 0.0,
            roughness: 1.0,
            occlusion: 0.0,
            orm_pbr: false,
            env: 1.0,
            clearcoat: 0.0,
            unlit: false,
            alpha: Alpha::Opaque,
            double_sided: false,
            paint: false,
            order: 0,
            casts_shadow: true,
            base_texture: None,
            orm_texture: None,
        }
    }
}

/// Cobalt distinguishes the recording vehicle from neutral traffic.
pub const EGO_PAINT: u32 = 0x073796;

/// The user's paint and trim. Apply once, before the ego GLB is uploaded.
/// Lighting, wheels, cabin and other road users retain their own materials.
#[derive(serde::Deserialize)]
pub struct Finish {
    color: u32,
    metallic: f32,
    roughness: f32,
    trim: String,
}

impl Finish {
    pub fn parse(json: &str) -> Result<Self, String> {
        let f: Self = serde_json::from_str(json).map_err(|e| e.to_string())?;
        if f.color > 0xffffff || !(0.0..=1.0).contains(&f.metallic) || !(0.0..=1.0).contains(&f.roughness) {
            return Err("Invalid vehicle finish".into());
        }
        Ok(f)
    }

    pub fn apply(&self, materials: &mut [MaterialParams]) {
        for m in materials {
            let rgb = if m.role == Role::Paint {
                m.metallic = self.metallic;
                m.roughness = self.roughness;
                m.clearcoat *= 1.0 - self.roughness;
                self.color
            } else if m.role == Role::Trim
                && matches!(m.name.as_str(), "Exterior" | "ExteriorFade" | "Exterior_Fade" | "Trim" | "Trim_Fade")
            {
                // The GLBs use "Chrome" and "Aluminum" for *interior*
                // parts. Exterior trim has a textured atlas on each car.
                let chrome = match self.trim.as_str() {
                    "black" => false,
                    "chrome" => true,
                    _ => continue,
                };
                m.metallic = if chrome { 0.94 } else { 0.12 };
                m.roughness = if chrome { 0.15 } else { 0.44 };
                m.env = if chrome { 1.45 } else { 0.65 };
                m.orm_pbr = false;
                if chrome { 0xe1e8f2 } else { 0x383a3f }
            } else {
                continue;
            };
            m.base[..3].copy_from_slice(&linear(rgb).to_array());
        }
    }
}

impl MaterialParams {
    /// A plain lit colour, for procedural meshes.
    pub fn color(hex: u32, roughness: f32) -> MaterialParams {
        let c = linear(hex);
        MaterialParams { base: [c.x, c.y, c.z, 1.0], roughness, env: 0.6, ..Default::default() }
    }

    /// Applies the studio restyle for a vehicle model. `ego` adds the
    /// replay's recording-car finish and window tweaks.
    pub fn restyle(mut self, ego: bool) -> MaterialParams {
        let name = self.name.to_ascii_lowercase();
        let textured = self.base_texture.is_some();
        // Fade materials are flagged transparent at alpha 1 so QtCar can fade
        // the roof; drawing them as glass makes pillars pop. Force opaque.
        if self.role != Role::Ground && self.alpha == Alpha::Blend && self.base[3] >= 0.99 {
            self.alpha = Alpha::Opaque;
        }
        match self.role {
            Role::Paint => {
                let rough = name.contains("rough");
                self.metallic = if ego { 0.28 } else { 0.25 };
                self.roughness = if ego { 0.38 } else if rough { 0.22 } else { 0.24 };
                self.clearcoat = if rough { 0.0 } else if ego { 0.4 } else { 1.0 };
                self.env = if ego { 0.60 } else { 1.35 };
                self.orm_pbr = false;
                self.paint = true;
                if ego {
                    let c = linear(EGO_PAINT);
                    self.base = [c.x, c.y, c.z, 1.0];
                }
            }
            Role::Glass => {
                let lamp = name.contains("light") || name.contains("lamp");
                let inner = name.contains("interior");
                let tinted = name.contains("tint");
                let c = linear(if lamp {
                    0x0a0e14
                } else if tinted {
                    0x020305
                } else {
                    0x030407
                });
                let opacity = if lamp {
                    0.1
                } else if inner {
                    0.28
                } else if tinted {
                    0.92
                } else if ego {
                    0.69
                } else {
                    0.86
                };
                self.base = [c.x, c.y, c.z, opacity];
                self.metallic = 0.0;
                self.roughness = if inner { 0.04 } else if ego && !lamp { 0.13 } else { 0.02 };
                self.env = if lamp {
                    1.6
                } else if inner {
                    0.35
                } else if ego {
                    0.74
                } else {
                    1.15
                };
                self.alpha = Alpha::Blend;
                self.double_sided = false;
                self.order = if lamp {
                    24
                } else if inner {
                    20
                } else {
                    EXTERIOR_GLASS_ORDER
                };
            }
            Role::Light => {
                if textured && self.base[..3].iter().all(|&c| c < 0.25) {
                    self.base = [0.84, 0.84, 0.86, self.base[3]];
                }
                // Let the passive red and silver reflectors show through
                // dark glass without adding an emissive brake light.
                self.metallic = 0.32;
                self.roughness = 0.21;
                self.env = 1.15;
                self.orm_pbr = false;
            }
            Role::Wheel => {
                for c in &mut self.base[..3] {
                    *c *= 2.25;
                }
                self.metallic = 0.48;
                self.roughness = 0.28;
                self.occlusion *= 0.72;
                self.env = 1.5;
                self.orm_pbr = false;
            }
            Role::Tyre => {
                // The tyre atlas already includes shading inside the tread.
                // Retain the grooves in the shadow of the wheel arch.
                if textured {
                    for c in &mut self.base[..3] {
                        *c = c.max(0.75) * 1.75;
                    }
                } else {
                    let c = linear(0x22252a);
                    self.base = [c.x, c.y, c.z, self.base[3]];
                }
                self.roughness = 0.74;
                self.metallic = 0.02;
                self.occlusion *= 0.55;
                self.env = 1.1;
                self.orm_pbr = false;
            }
            Role::Brake => {
                self.metallic = 0.88;
                self.roughness = 0.28;
                self.env = 1.5;
            }
            Role::Chrome => {
                self.metallic = 0.94;
                self.roughness = self.roughness.clamp(0.12, 0.24);
                self.env = 1.4;
            }
            Role::Interior => self.cabin(),
            Role::Trim
                if ["dash", "console", "pillar", "headliner", "steering", "cabin", "column", "plastic_white", "mirrorfade"]
                    .iter()
                    .any(|k| name.contains(k)) =>
            {
                self.cabin()
            }
            Role::Trim => {
                self.roughness = self.roughness.clamp(0.46, 0.68);
                self.env = 0.65;
            }
            Role::Ground => {
                // QtCar's baked contact shadow: the texture's alpha is the shape.
                self.base = [0.0, 0.0, 0.0, 0.58];
                self.unlit = true;
                self.alpha = Alpha::Blend;
                self.double_sided = true;
                self.order = 18;
                self.casts_shadow = false;
            }
            Role::Shell => {
                self.metallic = 0.28;
                self.roughness = 0.38;
                self.clearcoat = 0.4;
                self.env = if ego { 0.6 } else { 0.75 };
                self.orm_pbr = false;
                self.paint = true;
                // Lamps above `rear_y` on the tail only brake.
                self.lamp = Lamp { surface: Lamp::SHELL, rear_y: if ego { 1.03 } else { f32::MAX }, ..Lamp::default() };
                if ego {
                    let c = linear(EGO_PAINT);
                    self.base = [c.x, c.y, c.z, 1.0];
                }
            }
            Role::Other => {}
        }
        if name == "plates" {
            let c = linear(0xb7bdc5);
            self.base = [c.x, c.y, c.z, 1.0];
            self.roughness = 0.55;
            self.metallic = 0.15;
        }
        if self.alpha != Alpha::Opaque {
            self.casts_shadow = false;
        }
        self
    }

    fn cabin(&mut self) {
        for c in &mut self.base[..3] {
            *c *= 0.28;
        }
        self.roughness = 0.9;
        self.metallic = 0.02;
        self.env = 0.25;
        self.orm_pbr = false;
    }

    pub fn uniform(&self) -> MaterialUniform {
        let flag = |b: bool| if b { 1.0 } else { 0.0 };
        // Positive values select instance paint. Negative values identify
        // studio surfaces without changing the shared GPU layout.
        let surface = match self.role {
            Role::Shell => 2.,
            _ if self.paint => 1.,
            Role::Glass if self.order == EXTERIOR_GLASS_ORDER => -1.,
            Role::Wheel => -2.,
            Role::Tyre => -3.,
            _ => 0.,
        };
        MaterialUniform {
            base: self.base,
            lamp: self.lamp,
            pbr: [self.metallic, self.roughness, self.occlusion, self.env],
            flags: [flag(self.unlit), surface, self.clearcoat, flag(self.orm_pbr)],
        }
    }
}

/// `Material` in shaders/scene.wgsl (group 1, binding 0).
#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct MaterialUniform {
    pub base: [f32; 4],
    /// metallic, roughness, occlusion strength, environment scale
    pub pbr: [f32; 4],
    /// unlit, surface, clearcoat, ORM metallic/roughness
    pub flags: [f32; 4],
    pub lamp: Lamp,
}

#[cfg(test)]
mod tests {
    use super::*;

    fn named(name: &str, role: Option<&str>) -> MaterialParams {
        MaterialParams { name: name.into(), role: Role::from_extras(role, name), ..Default::default() }
    }

    #[test]
    fn roles_from_extras_or_name() {
        assert_eq!(Role::from_extras(Some("paint"), "x"), Role::Paint);
        assert_eq!(Role::from_extras(None, "PaintSkybox"), Role::Paint);
        assert_eq!(Role::from_extras(None, "ExteriorFade"), Role::Paint);
        assert_eq!(Role::from_extras(None, "GlassSkybox"), Role::Glass);
        assert_eq!(Role::from_extras(None, "Ground_Plane"), Role::Ground);
        assert_eq!(Role::from_extras(None, "carmidsize"), Role::Other);
    }

    #[test]
    fn live_ego_finish_is_limited_to_body_and_trim() {
        let finish = Finish::parse(r#"{"color":16711680,"metallic":0.1,"roughness":0.7,"trim":"black"}"#).unwrap();
        let mut parts = [
            named("Paint", Some("paint")).restyle(true),
            named("Exterior", Some("trim")).restyle(true),
            named("Tyre", Some("tyre")).restyle(true),
            named("Chrome", Some("chrome")).restyle(true),
        ];
        let tyre = parts[2].base;
        let cabin = parts[3].base;
        finish.apply(&mut parts);
        assert_eq!(parts[0].base, [1., 0., 0., 1.]);
        assert_eq!((parts[0].metallic, parts[0].roughness), (0.1, 0.7));
        assert_eq!(parts[1].roughness, 0.44);
        assert_eq!(parts[2].base, tyre);
        assert_eq!(parts[3].base, cabin);
        assert!(Finish::parse(r#"{"color":1,"metallic":1.2,"roughness":0.4,"trim":""}"#).is_err());
    }

    #[test]
    fn ego_paint_and_glass() {
        let paint = named("PaintSkybox", Some("paint")).restyle(true);
        assert!(paint.paint && paint.clearcoat > 0.0);
        assert!((paint.base[0] - linear(EGO_PAINT).x).abs() < 1e-6);
        let glass = named("GlassSkybox", Some("glass")).restyle(true);
        assert_eq!(glass.alpha, Alpha::Blend);
        assert_eq!(glass.base[3], 0.69);
        let traffic = named("PaintSkybox", Some("paint")).restyle(false);
        assert!(paint.roughness > traffic.roughness && paint.clearcoat < traffic.clearcoat);
        assert!(paint.env < traffic.env && glass.env < 1.);
        assert!(!glass.casts_shadow);
        let lamp = named("Glass_Lights", Some("glass")).restyle(true);
        assert!(lamp.order > glass.order);
        let inner = named("Glass_Interior", Some("glass")).restyle(true);
        assert!(inner.order < glass.order);
        assert_eq!(glass.uniform().flags[1], -1.);
        assert_eq!(inner.uniform().flags[1], 0.);
        assert_eq!(lamp.uniform().flags[1], 0.);
        assert_eq!(named("Rim", Some("wheel")).restyle(true).uniform().flags[1], -2.);
        assert_eq!(named("Rubber", Some("tyre")).restyle(true).uniform().flags[1], -3.);
    }

    #[test]
    fn fade_materials_turn_opaque_and_ground_blends() {
        let mut fade = named("MirrorFade", Some("trim"));
        fade.alpha = Alpha::Blend;
        let fade = fade.restyle(true);
        assert_eq!(fade.alpha, Alpha::Opaque);
        assert_eq!(fade.env, 0.25); // cabin trim
        let ground = named("Ground_Plane", Some("ground")).restyle(false);
        assert!(ground.unlit && ground.alpha == Alpha::Blend && !ground.casts_shadow);
    }

    #[test]
    fn shells_take_paint_and_only_the_own_car_has_a_high_stop_lamp() {
        let [own, other] = [true, false].map(|ego| named("shell", Some("shell")).restyle(ego));
        assert_eq!((own.uniform().flags[1], other.uniform().flags[1]), (2., 2.));
        assert!((own.base[2] - linear(EGO_PAINT).z).abs() < 1e-6);
        assert!(own.lamp.rear_y < 1.1 && other.lamp.rear_y > 10.);
    }

    #[test]
    fn uniform_layout_is_16_byte_aligned() {
        assert_eq!(std::mem::size_of::<MaterialUniform>() % 16, 0);
    }
}
