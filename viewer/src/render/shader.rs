//! Every WGSL module of the renderer. [`compile`] takes nothing else, and
//! clippy.toml keeps the device's own call out of reach, so the checks in
//! `tests` and in scripts/check-shaders.mjs see all of them.
use super::quality::BROWSER_DETAIL;

macro_rules! file {
    ($name:literal) => { include_str!(concat!("shaders/", $name, ".wgsl")) };
}

/// The native AP pane never shows recorded light: its shaders drop those
/// branches at compile time.
fn scene(browser: bool) -> String {
    format!("const REPLAY: bool = {browser};\n{}", file!("scene"))
}

macro_rules! modules {
    ($(#[$doc:meta])* $kind:ident { $($name:ident: $($file:literal)+;)+ }) => {
        $(#[$doc])*
        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        #[cfg_attr(feature = "native", allow(dead_code))] // the browser's
        pub enum $kind { $($name),+ }

        impl $kind {
            #[cfg(test)]
            const ALL: &[Self] = &[$(Self::$name),+];

            fn own(self) -> &'static str {
                match self { $(Self::$name => concat!($(file!($file), "\n"),+)),+ }
            }
        }
    };
}

modules! {
    /// scene.wgsl + env_common.wgsl + its own files. Layer bindings use group
    /// 1 from binding 8 up (model.wgsl declares the material's 0–3).
    Wgsl {
        Aerial: "aerial" "ground";
        Bridges: "ortho_sample" "bridges";
        Buildings: "ortho_sample" "buildings" "buildings_map";
        Canopy: "canopy";
        EnvSky: "env_sky";
        Glow: "glow";
        Heavens: "heavens";
        Hedges: "hedges";
        Horizon: "horizon";
        Lamps: "lamps";
        Meadow: "meadow";
        Paint: "paint";
        Park: "park";
        Precipitation: "precipitation";
        Road: "road";
        StreetPaint: "street_paint";
        Town: "town";
        Valley: "env_sky" "valley";
    }
}

modules! {
    /// Without the scene's uniforms.
    Plain {
        Body: "body";
        Mip: "mip";
        Orthophoto: "orthophoto";
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    // WebGL parses and validates every function in a module, even the ones
    // unused by its entry points. Only the model pipelines need model.wgsl.
    Model,
    /// Each look is a module of its own.
    Layer { layer: Wgsl, recorded: bool },
    Plain(Plain),
}

impl Source {
    fn wgsl(self, browser: bool) -> String {
        match self {
            Self::Model => format!("const RECORDED: i32 = -1;\n{}\n{}", scene(browser), file!("model")),
            Self::Layer { layer, recorded } =>
                format!("const RECORDED: i32 = {};\n{}\n{}\n{}", i32::from(recorded), scene(browser), file!("env_common"), layer.own()),
            Self::Plain(plain) => plain.own().into(),
        }
    }
}

#[allow(clippy::disallowed_methods)] // the one place
pub fn compile(device: &wgpu::Device, source: Source) -> wgpu::ShaderModule {
    device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some(&format!("{source:?}")),
        source: wgpu::ShaderSource::Wgsl(source.wgsl(BROWSER_DETAIL).into()),
    })
}

#[cfg(all(test, feature = "native"))]
mod tests;
