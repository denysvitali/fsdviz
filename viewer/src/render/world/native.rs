//! The map on the car: a folder, and pictures built into the program.
use super::{Budget, Decoder, Map, Pictures, Renderer, Select, World};
use map_render::Picture;

macro_rules! built_in {
    ($($name:literal),+) => { [$(($name, include_bytes!(concat!("../../../../", $name)))),+] };
}

/// In the order of [`map_render::PICTURES`].
const FILES: [(&str, &[u8]); map_render::PICTURES.len()] = built_in!(
    "assets/landscape/leaves.webp", "assets/landscape/bark.webp", "public/riva/asphalt.webp",
    "assets/landscape/facades.webp", "assets/landscape/turf.webp", "assets/landscape/hills.webp"
);

fn picture((name, file): (&str, &[u8])) -> Picture {
    let [w, h, rgba @ ..] = &super::decoded(file).unwrap_or_else(|| panic!("{name} is no picture"))[..] else { unreachable!() };
    Picture { size: [*w, *h], rgba: bytemuck::cast_slice(rgba).to_vec() }
}

fn pictures() -> Pictures {
    FILES.map(picture)
}

/// Opens the store of `FSDVIZ_MAPS`, once and at once.
#[derive(Default)]
pub struct Opening(bool);

impl Opening {
    pub fn poll(&mut self, r: &Renderer, _car: Option<(f64, f64)>) -> Option<World> {
        if std::mem::replace(&mut self.0, true) { return None; }
        let folder = crate::scenery::regional::maps_folder()?;
        // The car's tiles: nothing far, and little to hold.
        let budget = Budget { gpu: 192 << 20, cpu: 96 << 20, requests: 4 };
        let map = Map::new(Box::new(map_runtime::Folder::new(folder)), Select::Channel("rolling".into()), budget, Decoder::threads(1));
        Some(World::new(r, map, &pictures()))
    }
}

#[test]
fn has_the_pictures_the_map_wants() {
    assert_eq!(FILES.map(|f| f.0), map_render::PICTURES);
    assert!(pictures().iter().all(|p| p.rgba.len() as u32 == p.size[0] * p.size[1] * 4));
}
