//! Meshes that come and go share a few big buffers. In WebGL every buffer a
//! draw switches to costs four calls per attribute, and there are some thirty
//! models and a hundred chunks of buildings. Indices count from the start of
//! the page: WebGL2 has no base vertex.
use std::ops::Range;
use std::rc::{Rc, Weak};

pub struct Page {
    /// One for each stream of attributes.
    pub vertices: Vec<wgpu::Buffer>,
    pub indices: wgpu::Buffer,
}

/// A mesh's place in a page, free again once the last copy of it is dropped.
pub struct Place {
    pub page: Rc<Page>,
    /// Vertices, and indices.
    taken: [Range<u32>; 2],
}

impl Place {
    pub fn indices(&self) -> Range<u32> {
        self.taken[1].clone()
    }
}

struct Shelf {
    page: Rc<Page>,
    room: [u32; 2],
    places: Vec<Weak<Place>>,
}

pub struct Pages {
    label: &'static str,
    /// Bytes to a vertex in each stream.
    strides: &'static [usize],
    /// Vertices and indices to a page. A larger mesh gets one of its own.
    room: [u32; 2],
    shelves: Vec<Shelf>,
}

/// The first gap of `size` between what is taken, in any order.
fn gap(taken: impl Iterator<Item = Range<u32>>, room: u32, size: u32) -> Option<Range<u32>> {
    let mut taken: Vec<_> = taken.collect();
    taken.sort_by_key(|r| r.start);
    let mut start = 0;
    for r in taken {
        if r.start - start >= size { break; }
        start = r.end;
    }
    (room - start >= size).then(|| start..start + size)
}

impl Pages {
    pub fn new(label: &'static str, strides: &'static [usize], room: [u32; 2]) -> Self {
        Self { label, strides, room, shelves: vec![] }
    }

    /// Uploads a mesh, whose `indices` count from its own first vertex.
    pub fn add(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, vertices: &[&[u8]], indices: &[u32]) -> Rc<Place> {
        for shelf in &mut self.shelves { shelf.places.retain(|p| p.strong_count() > 0); }
        // An empty one stays for the next town.
        let mut spare = 0;
        self.shelves.retain(|s| !s.places.is_empty() || { spare += 1; spare == 1 });
        let count = vertices[0].len() / self.strides[0];
        assert!(vertices.len() == self.strides.len() && vertices.iter().zip(self.strides).all(|(v, stride)| v.len() == count * stride));
        let size = [count as u32, indices.len() as u32];
        let find = |s: &Shelf| {
            let places: Vec<_> = s.places.iter().filter_map(Weak::upgrade).collect();
            let [a, b] = [0, 1].map(|k| gap(places.iter().map(|p| p.taken[k].clone()), s.room[k], size[k]));
            Some([a?, b?])
        };
        let (at, taken) = self.shelves.iter().enumerate().find_map(|(i, s)| Some((i, find(s)?))).unwrap_or_else(|| {
            let room = [0, 1].map(|k| self.room[k].max(size[k]));
            let buffer = |stride: usize, room: u32, usage| device.create_buffer(&wgpu::BufferDescriptor {
                label: Some(self.label), size: stride as u64 * u64::from(room), usage: usage | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false,
            });
            let page = Page {
                vertices: self.strides.iter().map(|&stride| buffer(stride, room[0], wgpu::BufferUsages::VERTEX)).collect(),
                indices: buffer(size_of::<u32>(), room[1], wgpu::BufferUsages::INDEX),
            };
            self.shelves.push(Shelf { page: Rc::new(page), room, places: vec![] });
            (self.shelves.len() - 1, size.map(|n| 0..n))
        });
        let shelf = &mut self.shelves[at];
        let first = taken[0].start;
        for ((buffer, bytes), stride) in shelf.page.vertices.iter().zip(vertices).zip(self.strides) {
            crate::render::gpu::write_buffer(queue, buffer, u64::from(first) * *stride as u64, bytes);
        }
        let indices: Vec<u32> = indices.iter().map(|i| i + first).collect();
        crate::render::gpu::write_buffer(queue, &shelf.page.indices, u64::from(taken[1].start) * 4, bytemuck::cast_slice(&indices));
        let place = Rc::new(Place { page: shelf.page.clone(), taken });
        shelf.places.push(Rc::downgrade(&place));
        place
    }
}

#[cfg(test)]
mod tests {
    use super::gap;

    #[test]
    fn a_mesh_takes_the_first_gap_it_fits_in() {
        let at = |taken: &[std::ops::Range<u32>], size| gap(taken.iter().cloned(), 100, size);
        assert_eq!(at(&[], 100), Some(0..100));
        assert_eq!(at(&[], 101), None);
        assert_eq!(at(&[60..80, 0..30], 30), Some(30..60));
        assert_eq!(at(&[60..80, 0..30], 20), Some(30..50));
        assert_eq!(at(&[60..81, 0..31], 20), Some(31..51));
        assert_eq!(at(&[60..80, 0..50], 20), Some(80..100));
        assert_eq!(at(&[60..81, 0..50], 20), None);
        assert_eq!(at(&[50..100, 10..50], 10), Some(0..10));
    }
}
