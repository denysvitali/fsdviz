use super::{Fetched, MapSource, RequestId};
use crate::pool::Pool;
use std::io::{ErrorKind, Read};
use std::path::{Component, Path, PathBuf};

const THREADS: usize = 4;

/// A store on disk. Follows no symbolic links below its root.
pub struct Folder(Pool<(String, u32), Fetched>);

impl Folder {
    pub fn new(root: impl Into<PathBuf>) -> Self {
        let root = root.into();
        Self(Pool::new(THREADS, move |(path, max): (String, u32)| read(&root, &path, max)))
    }
}

pub(crate) fn read(root: &Path, path: &str, max: u32) -> Fetched {
    let mut at = root.to_owned();
    let mut length = None;
    for part in Path::new(path).components() {
        let Component::Normal(name) = part else { return Fetched::Failed };
        at.push(name);
        match at.symlink_metadata() {
            Ok(m) if m.is_symlink() => return Fetched::Failed,
            Ok(m) => length = m.is_file().then_some(m.len()),
            Err(e) if e.kind() == ErrorKind::NotFound => return Fetched::Missing,
            Err(_) => return Fetched::Failed,
        }
    }
    let Some(length) = length.filter(|l| *l <= u64::from(max)) else { return Fetched::Failed };
    let mut bytes = Vec::with_capacity(length as usize);
    // It may grow meanwhile.
    match std::fs::File::open(at).and_then(|f| f.take(u64::from(max) + 1).read_to_end(&mut bytes)) {
        Ok(n) if n <= max as usize => Fetched::Bytes(bytes),
        _ => Fetched::Failed,
    }
}

impl MapSource for Folder {
    fn start(&mut self, request: RequestId, path: &str, max: u32) {
        self.0.push(request, (path.to_owned(), max));
    }

    fn cancel(&mut self, request: RequestId) {
        self.0.cancel(request);
    }

    fn poll(&mut self, done: &mut Vec<(RequestId, Fetched)>) {
        done.extend(self.0.poll());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stays_inside_its_root() {
        let dir = std::env::temp_dir().join(format!("map-folder-{}", std::process::id()));
        std::fs::create_dir_all(dir.join("root/channels")).unwrap();
        std::fs::write(dir.join("secret"), b"no").unwrap();
        std::fs::write(dir.join("root/channels/a.pb"), b"yes").unwrap();
        std::os::unix::fs::symlink(dir.join("secret"), dir.join("root/link")).unwrap();
        std::os::unix::fs::symlink(&dir, dir.join("root/up")).unwrap();
        let root = dir.join("root");
        let get = |path: &str, max| read(&root, path, max);
        assert_eq!(get("channels/a.pb", 3), Fetched::Bytes(b"yes".to_vec()));
        assert_eq!(get("channels/a.pb", 2), Fetched::Failed);
        assert_eq!(get("channels/b.pb", 9), Fetched::Missing);
        for path in ["../secret", "/etc/passwd", "link", "up/secret", "channels", ""] {
            assert_eq!(get(path, 9999), Fetched::Failed, "{path}");
        }
        std::fs::remove_dir_all(dir).unwrap();
    }
}
