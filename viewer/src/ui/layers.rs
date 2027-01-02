//! Replay display modes, layer controls and playback presets.

macro_rules! layers {
    ($($name:ident = $key:literal, $label:literal, $on:literal;)*) => {
        /// One toggle of the Layers panel.
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
        pub enum Layer { $($name),* }

        impl Layer {
            pub const ALL: &'static [Layer] = &[$(Layer::$name),*];
            /// The scene.ts key (shared with the renderer's options).
            pub fn key(self) -> &'static str {
                match self { $(Layer::$name => $key),* }
            }
            pub fn label(self) -> &'static str {
                match self { $(Layer::$name => $label),* }
            }
            fn on_by_default(self) -> bool {
                match self { $(Layer::$name => $on),* }
            }
        }
    };
}

layers! {
    Instruments = "instruments", "Telemetry", true;
    Map = "map", "Route map", true;
    Fps = "fps", "Frame rate & resources", false;
    Route = "route", "APE path ribbon", true;
    Lanes = "lanes", "Road markings", true;
    Tracks = "tracks", "Road users", true;
    TurnArrows = "turnArrows", "Traffic turn arrows", true;
    Signals = "signals", "Traffic lights", true;
    Signs = "signs", "Signs and road markings", true;
    Obstacles = "obstacles", "Cones and obstacles", true;
    Contours = "contours", "Road relief", true;
    Barriers = "barriers", "Inferred barriers", false;
    Crossings = "crossings", "Inferred crossings", false;
    Volume = "volume", "BEV3D voxels", false;
    Proximity = "proximity", "360° contour", false;
    ParkAssist = "parkAssist", "Park assist", true;
    Surroundings = "surroundings", "Grass blades", false;
    Scenery = "scenery", "Sky and horizon", false;
    Golden = "golden", "Golden hour", false;
    SignalsOnly = "signalsOnly", "Signals only", false;
    Buildings = "buildings", "Illustrative buildings", false;
    RealBuildings = "realBuildings", "Real buildings & bridges", true;
    Aerial = "aerial", "Aerial imagery", true;
    Hills = "hills", "Real ground height", false;
    PerceivedRoad = "perceivedRoad", "Perceived road", false;
    Boundaries = "boundaries", "Lane estimates", false;
    VehicleLights = "vehicleLights", "Headlights & tail lights", true;
    Heading = "heading", "Heading arrows", false;
    Boxes = "boxes", "3D bounds", false;
    Labels = "labels", "Track IDs & range", false;
    Speeds = "speeds", "Traffic speed", false;
    Centers = "centers", "Lane centers", false;
    History = "history", "Motion trails", false;
    Points = "points", "Detection points", false;
    Raster = "raster", "Raw raster", false;
    Area = "area", "Inverse drivable area", false;
    Feature = "feature", "Crosswalk mask", false;
    Edges = "edges", "3D road edges", false;
    LinePoints = "linePoints", "Recorded lines", false;
    Lagu = "lagu", "LAGU points", false;
    Objects = "objects", "Class 1 objects", false;
    Furniture = "furniture", "Furniture 5 / 23", false;
    Planner = "planner", "Auto Park Planner", false;
    Destination = "destination", "Destination points", false;
    Parking = "parking", "Parking scans", false;
    Autopark = "autopark", "Autopark bays", false;
    Grid = "grid", "5 m grid", false;
    Thread = "thread", "Thin FSD path (Thread)", false;
    Hindsight = "hindsight", "Smooth with later data", false;
}

use crate::analysis::weather::Weather;
use crate::ui::icons;
use Layer::*;

/// The most common controls stay within reach while comparing modes.
pub const QUICK: &[Layer] = &[Route, Lanes, Tracks];

pub struct Group {
    pub title: &'static str,
    pub icon: icons::Icon,
    pub scene: &'static [Layer],
    /// Diagnostic overlays contribute to the badge on the Layers button.
    pub overlays: &'static [Layer],
}

pub const GROUPS: &[Group] = &[
    Group {
        title: "Display", icon: icons::EYE,
        scene: &[Hindsight, Thread, VehicleLights, Instruments, Map, Fps],
        overlays: &[Grid],
    },
    Group {
        title: "Traffic & signs", icon: icons::CAR,
        scene: &[TurnArrows, Signals, Signs, Obstacles],
        overlays: &[Speeds, Labels, History, Heading, Boxes],
    },
    Group {
        title: "Road & scenery", icon: icons::ROAD,
        scene: &[Contours, Barriers, Crossings, Scenery, RealBuildings, Aerial, Hills, PerceivedRoad, Buildings, Golden, Surroundings],
        overlays: &[Boundaries, Centers, Edges, LinePoints],
    },
    Group {
        title: "Sensors & parking", icon: icons::FOCUS_2,
        scene: &[ParkAssist],
        overlays: &[Parking, Autopark, Proximity, Points, Volume, Lagu, Objects, Furniture, Planner, Destination, Raster, Area, Feature],
    },
];

/// The raw raster overlays share one texture: at most one is on.
const EXCLUSIVE: [Layer; 3] = [Area, Feature, Raster];

/// Which layers are on: a bit set, cheap to copy into signals.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layers {
    toggles: u64,
    /// Background to resume when leaving Signals only.
    scene: DisplayMode,
    satellite_percent: u8,
    light: Light,
    outside: Outside,
}

impl Default for Layers {
    fn default() -> Self {
        Layer::ALL
            .iter()
            .filter(|l| l.on_by_default())
            .fold(Layers { toggles: 0, scene: DisplayMode::Satellite, satellite_percent: 80, light: Light::Display, outside: Outside::Real }, |s, &l| s.with(l, true))
    }
}

impl Layer {
    pub fn realism_only(self) -> bool {
        matches!(self, Buildings | RealBuildings | Aerial | Hills | PerceivedRoad | Scenery | Surroundings | Golden | Barriers | Crossings | Contours | Speeds | VehicleLights)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DisplayMode {
    Map,
    Hybrid,
    Satellite,
    Signals,
}

impl DisplayMode {
    pub const ALL: [Self; 4] = [Self::Map, Self::Hybrid, Self::Satellite, Self::Signals];

    pub fn uses_map(self) -> bool {
        matches!(self, Self::Map | Self::Hybrid)
    }

    pub fn photo_roofs(self) -> bool {
        matches!(self, Self::Hybrid | Self::Satellite)
    }

    /// The names hosts pass for the live views (docs/car.md).
    pub fn background(name: &str) -> Option<Self> {
        match name {
            "map" => Some(Self::Map),
            "hybrid" => Some(Self::Hybrid),
            "satellite" => Some(Self::Satellite),
            _ => None,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Map => "3D map",
            Self::Hybrid => "Hybrid",
            Self::Satellite => "Satellite",
            Self::Signals => SignalsOnly.label(),
        }
    }
}

/// The light over the scene.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Light {
    /// The car's fixed display light: the live dashboard and AP pane.
    #[default]
    Display,
    /// The sun and moon where they stood during the drive.
    Recorded,
    Day,
    Dusk,
    Night,
}

impl Light {
    /// What the replay offers. Display belongs to the live views.
    pub const CHOICES: [Self; 4] = [Self::Recorded, Self::Day, Self::Dusk, Self::Night];

    pub fn label(self) -> &'static str {
        match self {
            Self::Display => "Display",
            Self::Recorded => "Real",
            Self::Day => "Day",
            Self::Dusk => "Dusk",
            Self::Night => "Night",
        }
    }
}

/// The weather over a replay. Live views show what their host reports.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Outside {
    /// As it was where and when the drive was recorded.
    #[default]
    Real,
    Sun,
    Rain,
    Snow,
}

impl Outside {
    pub const CHOICES: [Self; 4] = [Self::Real, Self::Sun, Self::Rain, Self::Snow];

    pub fn label(self) -> &'static str {
        match self {
            Self::Real => "Real",
            Self::Sun => "Sun",
            Self::Rain => "Rain",
            Self::Snow => "Snow",
        }
    }

    /// What a fixed choice stands for.
    pub fn posed(self) -> Option<Weather> {
        let reading = match self {
            Self::Real => return None,
            Self::Sun => Weather::SUN,
            Self::Rain => Weather::RAIN,
            Self::Snow => Weather::SNOW,
        };
        Some(reading.weather(0.))
    }
}

impl Layers {
    pub fn replay() -> Self {
        Self { light: Light::Recorded, ..Self::default().show(DisplayMode::Map).with(Fps, true) }
    }

    pub fn light(self) -> Light {
        self.light
    }

    pub fn with_light(self, light: Light) -> Self {
        Self { light, ..self }
    }

    pub fn outside(self) -> Outside {
        self.outside
    }

    pub fn with_outside(self, outside: Outside) -> Self {
        Self { outside, ..self }
    }

    /// Asking for the weather tells where the drive was, as tiles do. Without
    /// both of their layers nothing is requested.
    pub fn asks_weather(self) -> bool {
        self.outside == Outside::Real && self.render_light() != Light::Display && (self.has(RealBuildings) || self.has(Aerial))
    }

    /// The T shortcut.
    pub fn next_light(self) -> Self {
        let at = Light::CHOICES.iter().position(|&l| l == self.light).map_or(0, |i| i + 1);
        self.with_light(Light::CHOICES[at % Light::CHOICES.len()])
    }

    /// Raw signals need even light. The illustrative landscape and Golden
    /// hour bring a photographed sky with their own sun.
    pub fn render_light(self) -> Light {
        let own = self.has(Golden) && self.has(Scenery) || self.landscape();
        if self.has(SignalsOnly) || self.raw_raster() || own { Light::Display } else { self.light }
    }

    pub fn mode(self) -> DisplayMode {
        if self.has(SignalsOnly) { DisplayMode::Signals } else { self.scene }
    }

    /// Disabling imagery should leave the map visible and remember Hybrid.
    pub fn render_mode(self) -> DisplayMode {
        match self.mode() {
            DisplayMode::Hybrid if !self.has(Aerial) || self.satellite_percent == 0 => DisplayMode::Map,
            mode => mode,
        }
    }

    /// Whether aerial photos are loaded and used. The 3D map never does.
    pub fn photos(self) -> bool {
        self.has(Aerial) && self.render_mode() != DisplayMode::Map
    }

    pub fn satellite_percent(self) -> u8 {
        self.satellite_percent
    }

    pub fn with_satellite_percent(self, value: u8) -> Self {
        Self { satellite_percent: value.min(100), ..self }
    }

    pub fn hybrid_mix(self) -> f32 {
        if self.render_mode() == DisplayMode::Hybrid { f32::from(self.satellite_percent) / 100. } else { 0. }
    }

    /// Keep the previous background while inspecting the signals.
    pub fn show(self, mode: DisplayMode) -> Self {
        match mode {
            DisplayMode::Signals => self.with(SignalsOnly, true),
            scene => Self { scene, ..self.with(SignalsOnly, false) },
        }
    }

    pub fn raw_raster(self) -> bool {
        EXCLUSIVE.iter().any(|&l| self.has(l))
    }

    pub fn has(self, l: Layer) -> bool {
        !(l.realism_only() && self.toggles & (1 << SignalsOnly as u8) != 0) && self.toggles & (1 << l as u8) != 0
    }
    pub fn with(self, l: Layer, on: bool) -> Self {
        let bit = 1 << l as u8;
        let toggles = if on { self.toggles | bit } else { self.toggles & !bit };
        Self { toggles, ..self }
    }
    /// The sky is a backdrop. Generating a landscape requires an explicit
    /// request for illustrative buildings as well as the road surface.
    pub fn landscape(self) -> bool {
        self.has(Scenery) && self.has(Buildings) && self.has(Contours)
    }
    /// A checkbox click: flips `l`, clearing the other raster overlays.
    pub fn toggle(self, l: Layer) -> Self {
        let on = !self.has(l);
        let base = if EXCLUSIVE.contains(&l) {
            EXCLUSIVE.iter().fold(self, |s, &x| s.with(x, false))
        } else {
            self
        };
        base.with(l, on)
    }
    /// "Jump to parking scans": proximity, scans and bays over markings.
    pub fn parking(self) -> Self {
        [
            (Proximity, true),
            (ParkAssist, true),
            (Parking, true),
            (Tracks, false),
            (Autopark, true),
            (Lanes, true),
        ]
        .into_iter()
        .chain(EXCLUSIVE.map(|l| (l, false)))
        .fold(self, |s, (l, on)| s.with(l, on))
    }
    /// The badge on the Layers button.
    pub fn debug_count(self) -> usize {
        GROUPS.iter().flat_map(|g| g.overlays).filter(|&&l| self.has(l)).count()
    }
}

/// Playback rates and their labels.
pub const RATES: [(f64, &str); 5] = [
    (0.25, "0.25×"),
    (0.5, "0.5×"),
    (1.0, "1×"),
    (2.0, "2×"),
    (4.0, "4×"),
];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn replay_modes_preserve_the_scene_and_layer_choices() {
        let replay = Layers::replay().toggle(Aerial).toggle(Boxes);
        assert_eq!(replay.mode(), DisplayMode::Map);
        assert_eq!(Layers::default().mode(), DisplayMode::Satellite);
        for mode in [DisplayMode::Map, DisplayMode::Hybrid, DisplayMode::Satellite] {
            let scene = replay.show(mode);
            let raw = scene.show(DisplayMode::Signals);
            assert_eq!(raw.mode(), DisplayMode::Signals);
            assert!(!raw.render_mode().uses_map() && !raw.render_mode().photo_roofs());
            assert_eq!(raw.toggle(SignalsOnly), scene);
            assert_eq!(raw.show(mode), scene);
            assert!(scene.has(Boxes) && !scene.has(Aerial));
        }
    }

    #[test]
    fn the_recorded_light_is_for_replay_and_yields_to_raw_and_illustrated_views() {
        assert_eq!(Layers::default().render_light(), Light::Display);
        let replay = Layers::replay();
        assert_eq!(replay.render_light(), Light::Recorded);
        for mode in [DisplayMode::Hybrid, DisplayMode::Satellite] {
            assert_eq!(replay.show(mode).render_light(), Light::Recorded);
        }
        let landscape = replay.with(Scenery, true).with(Buildings, true);
        for layers in [replay.show(DisplayMode::Signals), replay.toggle(Raster), landscape, replay.with(Scenery, true).with(Golden, true)] {
            assert_eq!((layers.render_light(), layers.light()), (Light::Display, Light::Recorded));
        }
        let mut turn = replay;
        for light in [Light::Day, Light::Dusk, Light::Night, Light::Recorded] {
            turn = turn.next_light();
            assert_eq!(turn.light(), light);
        }
        assert_eq!(turn, replay);
    }

    #[test]
    fn the_weather_is_only_asked_for_where_it_shows_and_tiles_are_allowed() {
        let replay = Layers::replay();
        assert!(replay.asks_weather() && replay.toggle(Aerial).asks_weather());
        for quiet in [Layers::default(), replay.toggle(Aerial).toggle(RealBuildings), replay.toggle(SignalsOnly), replay.with_outside(Outside::Rain)] {
            assert!(!quiet.asks_weather());
        }
        let looks = Outside::CHOICES.map(|o| o.posed().map(|w| (w.rain > 0., w.snow > 0., w.overcast() > 0.9)));
        assert_eq!(looks, [None, Some((false, false, false)), Some((true, false, true)), Some((false, true, true))]);
    }

    #[test]
    fn hybrid_slider_survives_switching_scenes_and_only_affects_hybrid() {
        let hybrid = Layers::replay().show(DisplayMode::Hybrid);
        assert_eq!(hybrid.hybrid_mix(), 0.8);
        let zero = hybrid.with_satellite_percent(0);
        assert_eq!(zero.mode(), DisplayMode::Hybrid);
        assert_eq!(zero.render_mode(), DisplayMode::Map);
        assert_eq!(zero.hybrid_mix(), 0.);
        assert_eq!(hybrid.with_satellite_percent(255).hybrid_mix(), 1.);
        let half = hybrid.with_satellite_percent(50);
        assert_eq!(half.hybrid_mix(), 0.5);
        assert_eq!(half.toggle(Aerial).hybrid_mix(), 0.);
        for mode in [DisplayMode::Map, DisplayMode::Satellite, DisplayMode::Signals] {
            assert_eq!(half.show(mode).hybrid_mix(), 0.);
            assert_eq!(half.show(mode).show(DisplayMode::Hybrid), half);
        }
    }

    #[test]
    fn hybrid_uses_the_map_and_roof_images_only_while_allowed() {
        let map = Layers::replay();
        let hybrid = map.show(DisplayMode::Hybrid);
        assert!(hybrid.render_mode().uses_map() && hybrid.render_mode().photo_roofs());
        assert!(map.render_mode().uses_map() && !map.render_mode().photo_roofs());
        assert!(!map.photos() && hybrid.photos() && map.show(DisplayMode::Satellite).photos());
        assert!(!hybrid.with_satellite_percent(0).photos() && !map.show(DisplayMode::Satellite).toggle(Aerial).photos());
        let offline = hybrid.toggle(Aerial);
        assert_eq!(offline.mode(), DisplayMode::Hybrid);
        assert_eq!(offline.render_mode(), DisplayMode::Map);
        assert_eq!(offline.toggle(Aerial), hybrid);
        assert_eq!(hybrid.show(DisplayMode::Satellite).show(DisplayMode::Map), map);
    }

    #[test]
    fn defaults_and_groups_cover_every_layer() {
        let d = Layers::default();
        assert!(d.has(Instruments) && d.has(Contours) && d.has(Lanes) && !d.has(SignalsOnly));
        assert!(d.has(Route) && !d.has(Thread));
        let thin = d.toggle(Thread);
        assert!(thin.has(Thread) && thin.has(Route));
        assert_eq!(thin.toggle(Route).toggle(Route), thin);
        assert!(d.has(TurnArrows) && !d.has(Fps));
        // Real scenery is on unless turned off; Signals only hides it.
        assert!(d.has(RealBuildings) && d.has(Aerial) && !d.has(Hills));
        assert!(!d.toggle(SignalsOnly).has(RealBuildings) && !d.toggle(SignalsOnly).has(Aerial));
        for l in [Scenery, Barriers, Crossings, Golden, Buildings, Surroundings] {
            assert!(!d.has(l));
            assert!(d.toggle(l).has(l));
        }
        assert_eq!(d.debug_count(), 0);
        let mut listed = QUICK.to_vec();
        for group in GROUPS {
            listed.extend_from_slice(group.scene);
            listed.extend_from_slice(group.overlays);
        }
        listed.push(SignalsOnly);
        assert_eq!(listed.len(), Layer::ALL.len());
        assert!(Layer::ALL.iter().all(|l| listed.contains(l)));
        assert!(Layer::ALL.len() <= 64);
    }

    #[test]
    fn illustrative_lights_are_independent_of_recorded_signals() {
        let day = Layers::default();
        assert!(day.has(VehicleLights));
        for lights in [true, false] {
            let choice = day.with(VehicleLights, lights);
            let raw = choice.toggle(SignalsOnly);
            assert!(!raw.has(VehicleLights));
            assert!(raw.has(TurnArrows) && raw.has(Signals));
            assert_eq!(raw.toggle(SignalsOnly).has(VehicleLights), lights);
        }
    }

    #[test]
    fn enabling_sky_alone_never_enables_a_landscape() {
        let sky = Layers::default().toggle(Scenery);
        assert!(!sky.landscape());
        assert!(!sky.toggle(Golden).landscape());
        let town = sky.toggle(Buildings);
        assert!(town.landscape());
        for layer in [Scenery, Contours, SignalsOnly] {
            assert!(!town.toggle(layer).landscape());
        }
    }

    #[test]
    fn switching_modes_preserves_vehicle_models_and_optional_bounds() {
        for boxes in [false, true] {
            let layers = Layers::default().with(Boxes, boxes);
            let signals = layers.toggle(SignalsOnly);
            assert!(signals.has(Tracks) && signals.has(TurnArrows));
            assert_eq!(signals.has(Boxes), boxes);
            assert!(!signals.has(Contours));
            assert_eq!(signals.toggle(SignalsOnly), layers);
        }
    }

    #[test]
    fn signals_only_preserves_personal_layer_choices() {
        let before = Layers::default().toggle(Buildings).toggle(Crossings).toggle(Labels);
        let mode = before.toggle(SignalsOnly);
        assert!(mode.has(Lanes) && mode.has(Labels) && mode.has(Tracks) && mode.has(Signals));
        assert!(Layer::ALL.iter().all(|&l| !l.realism_only() || !mode.has(l)));
        assert_eq!(mode.toggle(SignalsOnly), before);
    }

    #[test]
    fn badge_counts_diagnostics_across_groups_and_respects_the_display_mode() {
        let layers = Layers::default().toggle(Grid).toggle(Speeds).toggle(Centers).toggle(Volume).toggle(Scenery);
        assert_eq!(layers.debug_count(), 4);
        assert_eq!(layers.toggle(SignalsOnly).debug_count(), 3);
    }

    #[test]
    fn raster_overlays_are_exclusive() {
        let s = Layers::default().toggle(Area);
        assert!(s.has(Area) && s.raw_raster());
        let s = s.toggle(Raster);
        assert!(s.has(Raster) && !s.has(Area));
        assert!(!s.toggle(Raster).raw_raster());
        assert_eq!(s.debug_count(), 1);
        let p = s.parking();
        assert!(p.has(Parking) && p.has(Autopark) && !p.has(Tracks) && !p.has(Raster));
    }
}
