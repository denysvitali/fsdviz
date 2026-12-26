//! Where a recording's bytes come from, one chunk at a time.
use wasm_bindgen::{JsCast, JsValue};

use super::{js, sleep, FILE_TIMEOUT_MS};
use crate::render::frame::race_timeout;

/// Bytes per remote BYOB read into the reused buffer.
const CHUNK: u32 = 1 << 20;
/// Bytes per prefetched local file slice (2 MiB ≈ 3–4 compressed blocks).
const FILE_CHUNK: u64 = 2 << 20;
const STREAM_TIMEOUT_MS: i32 = 30_000;
const FILE_RETRIES: u32 = 2;
const MAX_EMPTY_READS: u32 = 16;

/// A byte stream: prefetched random-access slices for local files (immune to
/// ReadableStream BYOB stalls on mobile/SAF and retryable on hiccups), or a
/// timeout-protected ReadableStream reader for network responses.
pub enum Chunks {
    Slice {
        file: web_sys::File,
        size: u64,
        offset: u64,
        pending: Option<(u64, js_sys::Promise)>,
    },
    Stream {
        reader: Reader,
        empty: u32,
    },
}

pub enum Reader {
    /// Reads into the same buffer again and again.
    Byob(web_sys::ReadableStreamByobReader, Option<js_sys::Uint8Array>),
    Default(web_sys::ReadableStreamDefaultReader),
}

impl Reader {
    fn read(&mut self) -> Result<js_sys::Promise, String> {
        Ok(match self {
            Reader::Byob(reader, buffer) => {
                let view = buffer.take().ok_or("Read after the end")?;
                reader.read_with_array_buffer_view(&view)
            }
            Reader::Default(reader) => reader.read(),
        })
    }

    /// Takes back the buffer behind `bytes` for the next read.
    fn reuse(&mut self, bytes: &js_sys::Uint8Array) {
        let Reader::Byob(_, buffer) = self else { return };
        let backing = bytes.buffer();
        let cap = backing.byte_length();
        *buffer = Some(if cap > 0 {
            js_sys::Uint8Array::new_with_byte_offset_and_length(&backing, 0, cap.min(CHUNK))
        } else {
            js_sys::Uint8Array::new_with_length(CHUNK)
        });
    }

    fn cancel(&self) {
        let _ = match self {
            Reader::Byob(reader, _) => reader.cancel(),
            Reader::Default(reader) => reader.cancel(),
        };
    }
}

impl Chunks {
    pub fn file(file: web_sys::File) -> Chunks {
        let size = file.size().max(0.0) as u64;
        Chunks::Slice { file, size, offset: 0, pending: None }
    }

    pub fn new(stream: &web_sys::ReadableStream) -> Chunks {
        let reader = match web_sys::ReadableStreamByobReader::new(stream) {
            Ok(reader) => Reader::Byob(reader, Some(js_sys::Uint8Array::new_with_length(CHUNK))),
            Err(_) => Reader::Default(stream.get_reader().unchecked_into()),
        };
        Chunks::Stream { reader, empty: 0 }
    }

    fn slice_promise(file: &web_sys::File, start: u64, size: u64) -> Result<js_sys::Promise, String> {
        let end = (start + FILE_CHUNK).min(size);
        let part = file.slice_with_f64_and_f64(start as f64, end as f64).map_err(js)?;
        Ok(part.array_buffer())
    }

    /// The next bytes (a view valid until the next call), None at the end.
    pub async fn next(&mut self) -> Result<Option<js_sys::Uint8Array>, String> {
        match self {
            Chunks::Slice { file, size, offset, pending } => {
                if *offset >= *size {
                    *pending = None;
                    return Ok(None);
                }
                let start = *offset;
                let mut attempt = 0;
                loop {
                    let promise = match pending.take().filter(|(at, _)| *at == start) {
                        Some((_, p)) => p,
                        None => Self::slice_promise(file, start, *size)?,
                    };
                    match race_timeout(promise, FILE_TIMEOUT_MS, "File read timed out").await {
                        Ok(buf) => {
                            let bytes = js_sys::Uint8Array::new(buf.unchecked_ref());
                            let len = bytes.length() as u64;
                            if len == 0 {
                                return Err("File read ended early".into());
                            }
                            *offset = start + len;
                            if *offset < *size {
                                if let Ok(next_p) = Self::slice_promise(file, *offset, *size) {
                                    // Mark prefetched promise handled so a transient rejection before
                                    // the next iteration never triggers an unhandledrejection event.
                                    thread_local! {
                                        static NOOP: wasm_bindgen::closure::Closure<dyn FnMut(JsValue)> =
                                            wasm_bindgen::closure::Closure::new(|_| {});
                                    }
                                    NOOP.with(|cb| {
                                        let _ = next_p.catch(cb);
                                    });
                                    *pending = Some((*offset, next_p));
                                }
                            }
                            return Ok(Some(bytes));
                        }
                        Err(_) if attempt < FILE_RETRIES => {
                            attempt += 1;
                            sleep(100 * attempt as i32).await;
                        }
                        Err(err) => return Err(err),
                    }
                }
            }
            Chunks::Stream { reader, empty } => loop {
                let result = match race_timeout(reader.read()?, STREAM_TIMEOUT_MS, "Stream timed out").await {
                    Ok(v) => v,
                    Err(e) => {
                        reader.cancel();
                        return Err(e);
                    }
                };
                let field = |k: &str| js_sys::Reflect::get(&result, &k.into()).map_err(js);
                if field("done")?.as_bool() == Some(true) {
                    return Ok(None);
                }
                let bytes: js_sys::Uint8Array = field("value")?.unchecked_into();
                reader.reuse(&bytes);
                if bytes.length() == 0 {
                    *empty += 1;
                    if *empty > MAX_EMPTY_READS {
                        reader.cancel();
                        return Err("Stream stalled".into());
                    }
                    continue;
                }
                *empty = 0;
                return Ok(Some(bytes));
            },
        }
    }

    pub fn cancel(&mut self) {
        match self {
            Chunks::Slice { pending, .. } => *pending = None,
            Chunks::Stream { reader, .. } => reader.cancel(),
        }
    }
}
