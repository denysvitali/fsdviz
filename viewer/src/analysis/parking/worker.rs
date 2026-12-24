//! Exactly one paint memory per browser worker. Only placement information
//! and the JPEG cross to the worker. A batch returns just its final paint.
use super::memory::Scan;
use super::tracer::Tracer;
use super::SURFACE;
use bincode::serde::{decode_from_slice, encode_to_vec};
use serde::{de::DeserializeOwned, Deserialize, Serialize};

#[derive(Serialize, Deserialize)]
pub(crate) struct Request {
    pub restart: bool,
    pub last: bool,
    pub time: f64,
    pub scan: Scan,
}

pub(crate) fn encode<T: Serialize>(value: T) -> Result<Vec<u8>, &'static str> {
    encode_to_vec(value, bincode::config::standard()).map_err(|_| "Cannot encode parking data")
}

pub(crate) fn decode<T: DeserializeOwned>(bytes: &[u8]) -> Result<T, &'static str> {
    let config = bincode::config::standard().with_limit::<{ 4 << 20 }>();
    match decode_from_slice(bytes, config) {
        Ok((value, used)) if used == bytes.len() => Ok(value),
        _ => Err("Invalid parking data"),
    }
}

pub(super) fn fold(tracer: &mut Option<Tracer>, request: &[u8], rgba: &[u8]) -> Result<Vec<u8>, &'static str> {
    let Request { restart, last, time, mut scan } = decode(request)?;
    if rgba.len() != SURFACE[0] * SURFACE[1] * 4 {
        return Err("Unexpected parking tile size");
    }
    // The browser reclaims idle workers. Ask for the whole retained run
    // before accepting an incremental update on a fresh instance.
    if tracer.is_none() && !restart {
        return Ok(Vec::new());
    }
    scan.mask = rgba.chunks_exact(4).map(|p| p[0]).collect();
    let tracer = tracer.get_or_insert_with(Tracer::default);
    tracer.fold(restart, time, scan);
    let trace = if last {
        Some(tracer.read())
    } else {
        tracer.finish_scan();
        None
    };
    encode(trace)
}

#[cfg(target_arch = "wasm32")]
#[wasm_bindgen::prelude::wasm_bindgen(js_name = foldParking)]
pub fn fold_parking(request: &[u8], rgba: &[u8]) -> Result<Vec<u8>, wasm_bindgen::JsValue> {
    thread_local! {
        static TRACER: std::cell::RefCell<Option<Tracer>> = const { std::cell::RefCell::new(None) };
    }
    TRACER.with_borrow_mut(|tracer| fold(tracer, request, rgba)).map_err(Into::into)
}
