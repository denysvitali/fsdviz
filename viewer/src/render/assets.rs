//! Vehicle model bytes, fetched on demand and dropped after upload, so
//! WebAssembly memory never keeps a GLB. No vehicle maker's models ship with
//! this project. Where they come from:
//! - Road users are ours everywhere (assets/models, scripts/models.mjs):
//!   src/viewer.ts serves them to a page, the AP pane has them built in.
//! - The website's own car is ours too, or a visitor's from their browser
//!   (garage.rs).
//! - A page on the car registers a `globalThis.__FSDVIZ_MODEL__(name)` that
//!   reads the car's own files, and mounts with `firmware`. The AP pane gets
//!   them on stdin from its controller. Both also supply the pedestrian.
#[cfg(target_arch = "wasm32")]
use wasm_bindgen::{prelude::wasm_bindgen, JsCast, JsValue};
#[cfg(target_arch = "wasm32")]
use wasm_bindgen_futures::JsFuture;

/// A vehicle model by role. The four named cars exist only on a car.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Asset {
    Generic,
    /// The visitor's upload.
    Custom,
    Model3,
    ModelY,
    Highland,
    Juniper,
    Sedan,
    Suv,
    Pickup,
    Van,
    Semi,
    Minivan,
    Bus,
    Ambulance,
    Police,
    SchoolBus,
    FireEngine,
    Loader,
    GarbageTruck,
    Sweeper,
    Pedestrian,
}

impl Asset {
    /// The car's own models, in the replay's model picker order.
    pub const FIRMWARE: [Asset; 4] = [Asset::Model3, Asset::ModelY, Asset::Highland, Asset::Juniper];
    /// In the order of `traffic_body::Shape::VEHICLES`. The AP pane's
    /// controller sends the first five in this order.
    pub const VEHICLES: [Asset; 7] =
        [Asset::Sedan, Asset::Suv, Asset::Pickup, Asset::Van, Asset::Semi, Asset::Minivan, Asset::Bus];
    /// Track classes (`ape::OBJECTS`) with a livery or a body of their own.
    /// They are rare: each is fetched when the first of its class turns up.
    pub const SERVICE: [(u8, Asset); 7] = [
        (10, Asset::Ambulance), (11, Asset::Police), (12, Asset::SchoolBus), (13, Asset::FireEngine),
        (14, Asset::Loader), (24, Asset::GarbageTruck), (25, Asset::Sweeper),
    ];

    /// Ours, not the car's: the page serves it, the AP pane has it built in.
    #[cfg(target_arch = "wasm32")]
    fn traffic(self) -> bool {
        Asset::VEHICLES.contains(&self) || Asset::SERVICE.iter().any(|s| s.1 == self)
    }

    /// The name the host page and the AP pane's controller know it by.
    pub fn name(self) -> &'static str {
        match self {
            Asset::Generic => "Generic",
            Asset::Custom => "Custom",
            Asset::Model3 => "Model3",
            Asset::ModelY => "ModelY",
            Asset::Highland => "Highland",
            Asset::Juniper => "Juniper",
            Asset::Sedan => "carmidsize",
            Asset::Suv => "suv",
            Asset::Pickup => "pickuptruck",
            Asset::Van => "smalltruck",
            Asset::Semi => "largetruck",
            Asset::Minivan => "minivan",
            Asset::Bus => "bus",
            Asset::Ambulance => "ambulance",
            Asset::Police => "police",
            Asset::SchoolBus => "schoolbus",
            Asset::FireEngine => "fire",
            Asset::Loader => "construction",
            Asset::GarbageTruck => "garbage",
            Asset::Sweeper => "sweeper",
            Asset::Pedestrian => "walking_ped",
        }
    }

    /// The model picker's label.
    pub fn label(self) -> &'static str {
        match self {
            Asset::Generic => "Generic car",
            Asset::Custom => "My model",
            Asset::Model3 => "Model 3",
            Asset::ModelY => "Model Y",
            Asset::Highland => "Model 3 · Highland",
            Asset::Juniper => "Model Y · Juniper",
            other => other.name(),
        }
    }

    /// One of the car's own models by name.
    pub fn firmware(name: &str) -> Option<Asset> {
        Asset::FIRMWARE.into_iter().find(|a| a.name().eq_ignore_ascii_case(name))
    }

    /// Lamp layout: (Model Y, refreshed). The generic car shares the first.
    pub fn layout(self) -> (bool, bool) {
        (matches!(self, Asset::ModelY | Asset::Juniper), matches!(self, Asset::Highland | Asset::Juniper))
    }
}

#[cfg(any(target_arch = "wasm32", feature = "native"))]
thread_local! {
    static FIRMWARE: std::cell::Cell<bool> = const { std::cell::Cell::new(cfg!(feature = "native")) };
}

/// Whether the host serves the car's own models (`mount`'s `firmware`).
#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub fn firmware() -> bool {
    FIRMWARE.get()
}

#[cfg(target_arch = "wasm32")]
pub fn set_firmware(on: bool) {
    FIRMWARE.set(on);
}

/// The model's GLB, copied into WebAssembly memory for parsing only:
/// drop it once the model is on the GPU.
#[cfg(target_arch = "wasm32")]
pub async fn load(asset: Asset) -> Result<Vec<u8>, String> {
    if asset == Asset::Custom {
        return super::garage::load().await;
    }
    request(asset).bytes().await
}

/// Asks the page for a model right away. Several on their way at once arrive
/// sooner than one after the other.
#[cfg(target_arch = "wasm32")]
pub fn request(asset: Asset) -> Request {
    ask(if asset.traffic() { "__FSDVIZ_TRAFFIC__" } else { "__FSDVIZ_MODEL__" }, asset.name())
}

/// The controller's stream has an order of its own: read when it's its turn.
#[cfg(feature = "native")]
pub fn request(asset: Asset) -> Request {
    Request(asset)
}

/// Bytes on their way.
#[cfg(target_arch = "wasm32")]
pub struct Request {
    name: String,
    reply: Result<JsFuture, String>,
}

#[cfg(feature = "native")]
pub struct Request(Asset);

impl Request {
    #[cfg(target_arch = "wasm32")]
    pub async fn bytes(self) -> Result<Vec<u8>, String> {
        let Request { name, reply } = self;
        let value = reply?.await.map_err(|e| failed(&name, e))?;
        if !value.is_instance_of::<js_sys::ArrayBuffer>() {
            return Err(format!("{name} is not available here"));
        }
        Ok(js_sys::Uint8Array::new(&value).to_vec())
    }

    #[cfg(feature = "native")]
    pub async fn bytes(self) -> Result<Vec<u8>, String> {
        load(self.0).await
    }
}

macro_rules! photos {
    ($first:ident = $first_name:literal $(, $name:ident = $file:literal)+ $(,)?) => {
        /// A photo of the sky, the ground or a façade by its file in
        /// assets/landscape. Together they are a third of the viewer's size,
        /// and no look needs all of them.
        #[cfg(any(target_arch = "wasm32", feature = "native"))]
        #[cfg_attr(feature = "native", allow(dead_code))] // it has a few built in
        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        pub enum Photo { $first, $($name),+ }

        #[cfg(target_arch = "wasm32")]
        impl Photo {
            pub fn name(self) -> &'static str {
                match self { Self::$first => $first_name, $(Self::$name => $file),+ }
            }
        }

        // Each page says where every one of them is, or it doesn't compile.
        #[cfg(target_arch = "wasm32")]
        #[wasm_bindgen(typescript_custom_section)]
        const PHOTO: &'static str = concat!("export type Photo = \"", $first_name, "\"" $(, " | \"", $file, "\"")+, ";");
    };
}

photos! {
    Asphalt = "asphalt", Bays = "bays", Crowns = "crowns", Facades = "facades", Grass = "grass",
    Hills = "hills", Palazzo = "palazzo", Sunset = "sunset", Turf = "turf",
}

/// The models that `Asset::traffic` holds for, by name.
#[cfg(any(test, target_arch = "wasm32"))]
#[cfg_attr(target_arch = "wasm32", wasm_bindgen(typescript_custom_section))]
const TRAFFIC: &str = r#"export type TrafficModel = "carmidsize" | "suv" | "pickuptruck" | "smalltruck" | "largetruck" | "minivan" | "bus"
  | "ambulance" | "police" | "schoolbus" | "fire" | "construction" | "garbage" | "sweeper";"#;

#[cfg(target_arch = "wasm32")]
pub fn photo(photo: Photo) -> Request {
    ask("__FSDVIZ_PHOTO__", photo.name())
}

#[cfg(target_arch = "wasm32")]
fn failed(name: &str, e: JsValue) -> String {
    format!("{name}: {}", e.dyn_ref::<js_sys::Error>().map_or_else(|| format!("{e:?}"), |e| String::from(e.message())))
}

/// Bytes the page's `hook` returns for `name`.
#[cfg(target_arch = "wasm32")]
fn ask(hook: &str, name: &str) -> Request {
    let reply = || {
        let hook = js_sys::Reflect::get(&js_sys::global(), &hook.into()).map_err(|e| failed(name, e))?;
        let hook = hook.dyn_ref::<js_sys::Function>().ok_or_else(|| format!("{name}: the page has no loader"))?;
        let promise = hook.call1(&JsValue::NULL, &name.into()).map_err(|e| failed(name, e))?;
        Ok(JsFuture::from(js_sys::Promise::resolve(&promise)))
    };
    Request { name: name.into(), reply: reply() }
}

/// The controller sends the converted GLBs once at startup, before the
/// live stream. Verify the asset name so a version mismatch cannot silently
/// substitute the wrong model. No network or writable model directory.
#[cfg(feature = "native")]
pub async fn load(asset: Asset) -> Result<Vec<u8>, String> {
    // No controller: ours stand in for the car's.
    #[cfg(test)]
    if asset == Asset::Pedestrian || Asset::FIRMWARE.contains(&asset) {
        let name = if asset == Asset::Pedestrian { "pedestrian" } else { "car" };
        return std::fs::read(format!("{}/../assets/models/{name}.glb", env!("CARGO_MANIFEST_DIR"))).map_err(|e| e.to_string());
    }
    macro_rules! model {
        ($name:literal) => {
            &include_bytes!(concat!("../../../assets/models/", $name, ".glb"))[..]
        };
    }
    let ours = match asset {
        Asset::Sedan => model!("sedan"),
        Asset::Suv => model!("suv"),
        Asset::Pickup => model!("pickup"),
        Asset::Van => model!("van"),
        Asset::Semi => model!("truck"),
        Asset::Minivan => model!("minivan"),
        Asset::Bus => model!("bus"),
        Asset::Ambulance => model!("ambulance"),
        Asset::Police => model!("police"),
        Asset::SchoolBus => model!("schoolbus"),
        Asset::FireEngine => model!("fire"),
        Asset::Loader => model!("construction"),
        Asset::GarbageTruck => model!("garbage"),
        Asset::Sweeper => model!("sweeper"),
        _ => return read_asset(&mut std::io::stdin().lock(), asset.name(), 12..=16 << 20),
    };
    // The controller still sends the car's own versions of the first five.
    // Read past them (they may be empty) to reach what follows.
    if cfg!(not(test)) && Asset::VEHICLES[..5].contains(&asset) {
        read_asset(&mut std::io::stdin().lock(), asset.name(), 0..=16 << 20)?;
    }
    Ok(ours.to_vec())
}

#[cfg(feature = "native")]
pub fn plate() -> Result<Vec<u8>, String> {
    #[cfg(test)]
    return Ok(vec![]);
    #[cfg(not(test))]
    read_asset(&mut std::io::stdin().lock(), "plate", 0..=1 << 20)
}

#[cfg(feature = "native")]
fn read_asset(input: &mut impl std::io::Read, expected: &str, valid: std::ops::RangeInclusive<usize>) -> Result<Vec<u8>, String> {
    let mut header = [0; 20];
    input.read_exact(&mut header).map_err(|e| e.to_string())?;
    let len = u32::from_le_bytes(header[16..].try_into().unwrap()) as usize;
    let mut name = [0; 16];
    name[..expected.len()].copy_from_slice(expected.as_bytes());
    if header[..16] != name || !valid.contains(&len) {
        return Err(format!("Invalid asset header for {expected}"));
    }
    let mut bytes = vec![0; len];
    input.read_exact(&mut bytes).map_err(|e| e.to_string())?;
    Ok(bytes)
}

#[cfg(all(test, feature = "native"))]
#[test]
fn model_header_checks_name_and_length_before_reading() {
    let mut bytes = [0; 32];
    let read_model = |mut input: &[u8], asset: Asset| read_asset(&mut input, asset.name(), 12..=16 << 20);
    bytes[..6].copy_from_slice(b"Model3");
    bytes[16] = 12;
    assert_eq!(read_model(&bytes, Asset::Model3).unwrap().len(), 12);
    assert!(read_model(&bytes, Asset::ModelY).is_err());
    assert!(read_model(&bytes[..31], Asset::Model3).is_err());
    bytes[19] = 1;
    assert!(read_model(&bytes, Asset::Model3).is_err());
    let mut bytes = [0; 32];
    bytes[..5].copy_from_slice(b"plate");
    let mut input = &bytes[..];
    assert!(read_asset(&mut input, "plate", 0..=1 << 20).unwrap().is_empty());
    assert_eq!(input.len(), 12);
    bytes[16..20].copy_from_slice(&((1u32 << 20) + 1).to_le_bytes());
    assert!(read_asset(&mut &bytes[..], "plate", 0..=1 << 20).is_err());
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_page_is_asked_for_the_models_it_serves() {
        let mut typed: Vec<_> = TRAFFIC.split('"').skip(1).step_by(2).collect();
        let mut asked: Vec<_> = Asset::VEHICLES.into_iter().chain(Asset::SERVICE.map(|s| s.1)).map(Asset::name).collect();
        typed.sort_unstable();
        asked.sort_unstable();
        assert_eq!(typed, asked);
    }
}
