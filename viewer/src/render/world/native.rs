//! The map on the car: a folder, a cache and the network (docs/hosting.md), and
//! pictures built into the program.
use super::{Budget, Decoder, Map, Ready, Renderer, Select, World, CHANNEL};
use map_runtime::{Config, Depot};

macro_rules! built_in {
    ($($name:literal),+) => { [$(($name, include_bytes!(concat!("../../../../", $name)))),+] };
}

/// In the order of [`map_render::PICTURES`].
const FILES: [(&str, &[u8]); map_render::PICTURES.len()] = built_in!(
    "assets/landscape/leaves.webp", "assets/landscape/bark.webp", "assets/landscape/ground.webp",
    "assets/landscape/facades.webp", "assets/landscape/lawn.webp", "assets/landscape/hills.webp", "assets/landscape/relief.webp",
    "assets/landscape/shops.webp"
);

fn pictures() -> impl Iterator<Item = Ready> {
    FILES.iter().enumerate().map(|(i, (name, file))| super::ready(i, file).unwrap_or_else(|| panic!("{name} is no picture")))
}

/// Opens the depot of `FSDVIZ_MAPS`, `FSDVIZ_MAPS_URL` and `FSDVIZ_MAPS_CACHE`,
/// once and at once.
#[derive(Default)]
pub struct Opening(bool);

impl Opening {
    pub fn poll(&mut self, r: &Renderer, _car: Option<(f64, f64)>) -> Option<World> {
        if std::mem::replace(&mut self.0, true) { return None; }
        if !Self::possible() { return None; }
        let depot = Depot::open(Config::from_env()).inspect_err(|e| eprintln!("Map: {e}")).ok()?;
        let budget = Budget { gpu: 192 << 20, cpu: 96 << 20, requests: 8 };
        let map = Map::new(Box::new(depot.source()), Select::Channel(CHANNEL.into()), budget, Decoder::threads(1));
        let mut world = World::new(r, map).fetching(Source(depot));
        world.dress(pictures());
        Some(world)
    }

    /// Never late.
    pub fn dress(&mut self, _: &mut World) {}

    pub fn possible() -> bool {
        static SET: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        *SET.get_or_init(|| { let c = Config::from_env(); c.folder.is_some() || c.url.is_some() })
    }

    pub fn pending(&self) -> bool {
        false
    }
}

/// Where the look-ahead gets its tiles.
pub struct Source(Depot);

impl Source {
    pub fn ahead(&self, snapshot: &map_format::proto::Snapshot) -> super::Ahead {
        super::Ahead::new(Box::new(self.0.source()), Decoder::threads(1), snapshot, Default::default())
    }

    /// Looks for a new map, at most once a day.
    pub fn refresh(&self, place: (f64, f64)) {
        self.0.refresh(CHANNEL, place, false);
    }
}

#[test]
fn has_the_pictures_the_map_wants() {
    assert_eq!(FILES.map(|f| f.0), map_render::PICTURES);
    assert_eq!(pictures().count(), FILES.len());
}
