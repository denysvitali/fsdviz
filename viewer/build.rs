//! The public browser fetches immutable tiles. Cars and local captures read
//! those same compressed bytes on demand without a new controller record.
use serde_json::Value;
use std::fmt::Write;
use std::{env, fs, path::PathBuf};

fn main() {
    // Only the first ten seconds of the synthetic demo are needed for
    // dashboard previews. Keep the remaining blocks out of the car bundle.
    let demo = "../public/examples/zurich.fsdv2";
    println!("cargo:rerun-if-changed={demo}");
    let bytes = fs::read(demo).unwrap();
    let stored = u32::from_le_bytes(bytes[8..12].try_into().unwrap()) as usize;
    fs::write(PathBuf::from(env::var_os("OUT_DIR").unwrap()).join("preview.fsdv2"), &bytes[..20 + stored]).unwrap();

    let dir = PathBuf::from("../public/streets");
    let catalog = dir.join("index.json");
    println!("cargo:rerun-if-changed={}", catalog.display());
    let manifest: Value = serde_json::from_slice(&fs::read(catalog).unwrap()).unwrap();
    assert_eq!(manifest["version"], 1);
    // The native binary maps these bytes from disk. Dashboard and capture
    // use Wasm custom sections so decoder workers don't each initialize a
    // second copy of every region in their own linear memory.
    let bundled = env::var_os("CARGO_FEATURE_NATIVE").is_some();
    let mut tiles = std::collections::BTreeMap::new();
    for (name, city) in manifest["cities"].as_object().unwrap() {
        assert!(name.bytes().all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == b'-'));
        for row in city["live"].as_array().unwrap() {
            let (x, y, hash): (u32, u32, String) = serde_json::from_value(row.clone()).unwrap();
            assert!(x < 16384 && y < 16384 && hash.len() == 20 && hash.bytes().all(|c| c.is_ascii_hexdigit()));
            let file = format!("{name}/{hash}.zst");
            assert!(dir.join(&file).is_file(), "Missing regional detail {file}");
            assert!(tiles.insert((x, y), file).is_none(), "Overlapping regional tile {x}/{y}");
        }
    }
    let mut generated = String::from("&[\n");
    for ((x, y), file) in tiles {
        let data = if bundled {
            format!(r#"include_bytes!(concat!(env!("CARGO_MANIFEST_DIR"), "/../public/streets/{file}"))"#)
        } else {
            "&[]".to_owned()
        };
        writeln!(generated, r#"    (({x}, {y}), "./streets/{file}", {data}),"#).unwrap();
    }
    generated.push(']');
    fs::write(PathBuf::from(env::var_os("OUT_DIR").unwrap()).join("regional.rs"), generated).unwrap();
}
