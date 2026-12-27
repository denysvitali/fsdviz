//! Reads local map folders. Every component is opened on its own, relative to
//! a directory descriptor. Never follows links or waits on a FIFO.
use rustix::fs::{openat, Mode, OFlags, CWD};
use std::{fs::File, io::Read, path::Path};

const FLAGS: OFlags = OFlags::RDONLY.union(OFlags::CLOEXEC).union(OFlags::NOFOLLOW);

pub fn open(dir: &Path) -> Option<File> {
    Some(openat(CWD, dir, FLAGS | OFlags::DIRECTORY, Mode::empty()).ok()?.into())
}

/// `name` must be a single validated component.
pub fn subdirectory(dir: &File, name: &str) -> Option<File> {
    Some(openat(dir, name, FLAGS | OFlags::DIRECTORY, Mode::empty()).ok()?.into())
}

/// A file with 1 to `max` bytes.
pub fn bounded(dir: &File, name: &str, max: usize) -> Option<Vec<u8>> {
    let file = File::from(openat(dir, name, FLAGS | OFlags::NONBLOCK, Mode::empty()).ok()?);
    let meta = file.metadata().ok()?;
    if !meta.is_file() || !(1..=max as u64).contains(&meta.len()) { return None; }
    let mut bytes = Vec::with_capacity(meta.len() as usize + 1);
    file.take(meta.len() + 1).read_to_end(&mut bytes).ok()?;
    (bytes.len() == meta.len() as usize).then_some(bytes)
}
