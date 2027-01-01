import { constants, crc32, zstdCompressSync } from "node:zlib";
import { u8, u16, u32, f32, f64, i16, vector, message } from "../uisv.mjs";
import { records, magic, requireValid } from "./read.mjs";
import { position } from "./route.mjs";

export const epoch = BigInt(Date.UTC(2000, 0, 1, 12)) * 1_000_000n;
const source = Buffer.from("demo");
const byte = (t, j) => t.b[t.field(j, 1)] ?? 0;
function float(t, j, i = 0) {
  const p = t.field(j, 4 * (i + 1));
  const x = p ? t.b.readFloatLE(p + i * 4) : 0;
  requireValid(Number.isFinite(x), "Invalid scene geometry");
  return x;
}

function localId(ids, id) {
  if (!ids.has(id)) ids.set(id, ids.size + 1);
  return ids.get(id);
}

function lane(t, j) {
  const v = t.vector(j, 28);
  requireValid(v && v.count <= 64);
  return vector(v.count, Buffer.concat(Array.from({ length: v.count }, (_, i) => {
    const values = [0, 4, 8, 12].map(k => t.b.readFloatLE(v.pos + i * 28 + k));
    requireValid(values.every(Number.isFinite));
    return f32(...values, 0, 0, 0);
  })));
}

function forecast(t, j, stride) {
  const v = t.vector(j, stride * 2);
  if (!v || !v.count) return vector(0, Buffer.alloc(0));
  requireValid(v.count === 40);
  return vector(v.count, Buffer.concat(Array.from({ length: v.count }, (_, i) => {
    const read = k => t.b.readInt16LE(v.pos + (i * stride + k) * 2);
    return stride === 5 ? i16(read(0), read(1), read(2), read(3), 0) : i16(read(0), read(1), read(2));
  })));
}

// Rebuild only numeric fields consumed by replay. No opaque buffers,
// original identifiers, source strings, navigation text or wall clocks.
function projector() {
  const tracks = new Map(), landmarks = new Map();
  let origin, frame = 0;
  return (id, t) => {
    switch (id) {
      case 1: {
        const v = { 0: u8(byte(t, 0)), 1: f32(float(t, 1)), 2: f32(float(t, 2)), 4: u8(byte(t, 4)),
          5: u8(byte(t, 5)), 7: f32(float(t, 7)), 8: f32(float(t, 8)), 14: f32(float(t, 14)) };
        const p = t.field(11, 16);
        if (p) {
          const key = t.b.readUInt32LE(p), x = float(t, 11, 1), y = float(t, 11, 2);
          if (origin?.key !== key) {
            origin = { key, x, y };
            frame++;
          }
          v[11] = Buffer.concat([u32(frame), f32(x - origin.x, y - origin.y, float(t, 11, 3))]);
        }
        return v;
      }
      case 2: {
        const index = t.field(5);
        return {
          0: (t.children(0) ?? []).map(c => ({
            0: u8(byte(c, 0)), 1: u8(byte(c, 1)),
            2: f32(float(c, 2), float(c, 2, 1), 0, 0, 0, float(c, 2, 5)),
            3: f32(float(c, 3), float(c, 3, 1), float(c, 3, 2)),
            4: f32(float(c, 4), float(c, 4, 1), 0, 0, 0, float(c, 4, 5)),
            5: u16(localId(tracks, c.field(5, 2) ? c.b.readUInt16LE(c.field(5, 2)) : 0)),
            12: u8(byte(c, 12)),
          })),
          1: (t.children(1) ?? []).map(c => ({
            0: u16(byte(c, 0)), 2: f32(float(c, 2), float(c, 2, 1), float(c, 2, 2), 0, 0, float(c, 2, 5)),
            4: u32(c.field(4) ? localId(landmarks, c.b.readUInt32LE(c.field(4))) : 0),
          })),
          4: f32(float(t, 4)), 5: u32(index ? t.b.readUInt32LE(index) : 0),
        };
      }
      case 3: return { 0: (t.children(0) ?? []).map(c => ({
        0: u8(byte(c, 0)), 1: u8(byte(c, 1)), 11: f32(float(c, 11), float(c, 11, 1), float(c, 11, 2)),
      })) };
      case 4: return { 0: (t.children(0) ?? []).map(c => ({
        3: lane(c, 3), 4: lane(c, 4), 5: lane(c, 5), 6: u8(byte(c, 6)), 9: u8(byte(c, 9)), 10: u8(byte(c, 10)),
      })) };
      case 9: {
        const fix = position(t, 26);
        if (fix) return { 26: f64(fix.lat, fix.lon), 27: f32(float(t, 27)) };
        break;
      }
      case 23: {
        const path = forecast(t, 4, 5);
        if (path.count) return { 4: path, 14: forecast(t, 14, 3) };
      }
    }
  };
}

export function frame(ns, seq, id, fields) {
  const body = message({ 0: u32(seq, 0), 1: u8(id), 2: fields });
  const head = Buffer.alloc(14);
  head.writeBigInt64LE(ns);
  head.writeUInt16LE(source.length, 8);
  head.writeUInt32LE(body.length, 10);
  const crc = crc32(body, crc32(source, crc32(head)));
  return Buffer.concat([head, u32(crc), source, body]);
}

export function block(bytes) {
  // The Rust decoder requires a single segment with a declared size.
  const compressed = zstdCompressSync(bytes, { pledgedSrcSize: bytes.length, params: { [constants.ZSTD_c_windowLog]: 22 } });
  const data = compressed.length < bytes.length ? compressed : bytes;
  return Buffer.concat([u32(data.length, bytes.length, crc32(bytes)), data]);
}

export function excerpt(file, { from, to }) {
  const project = projector(), out = [magic];
  let batch = [], size = 0, seq = 0;
  function flush() {
    if (size) out.push(block(Buffer.concat(batch)));
    batch = [];
    size = 0;
  }
  for (const { ns, id, table } of records(file)) {
    if (ns < from || ns > to) continue;
    const fields = project(id, table);
    if (!fields) continue;
    const bytes = frame(epoch + (ns - from) / 1_000_000n * 1_000_000n, seq++, id, fields);
    requireValid(bytes.length <= 4 << 20);
    if (size + bytes.length > 4 << 20) flush();
    batch.push(bytes);
    size += bytes.length;
  }
  flush();
  return Buffer.concat(out);
}
