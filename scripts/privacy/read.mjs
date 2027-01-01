import { crc32, zstdDecompressSync } from "node:zlib";

export const magic = Buffer.from("FSDLOG\0\x02");
const compressed = Buffer.from("compdat\0");

export function requireValid(ok, reason = "Malformed recording") {
  if (!ok) throw Error(reason);
}

// Raw LZ4 block, same expansion limit as log/decode.rs. Scratch is
// reused, so consumers must finish reading each table before advancing.
function unpack(src, out) {
  let i = 8, n = 0;
  function length(len) {
    if (len === 15) {
      let b;
      do { b = src.readUInt8(i++); len += b; } while (b === 255);
    }
    return len;
  }
  while (i < src.length) {
    const token = src[i++], literals = length(token >> 4);
    requireValid(i + literals <= src.length && n + literals <= out.length);
    src.copy(out, n, i, i + literals);
    n += literals;
    i += literals;
    if (i === src.length) break;
    const back = src.readUInt16LE(i);
    i += 2;
    const end = n + 4 + length(token & 15);
    requireValid(back && back <= n && end <= out.length);
    for (; n < end; n++) out[n] = out[n - back];
  }
  return out.subarray(0, n);
}

class Table {
  constructor(b, slot) {
    this.b = b;
    this.p = slot + b.readUInt32LE(slot);
    this.v = this.p - b.readInt32LE(this.p);
    this.size = b.readUInt16LE(this.v);
    this.end = this.p + b.readUInt16LE(this.v + 2);
    requireValid(this.size >= 4 && this.v + this.size <= b.length && this.end <= b.length);
  }

  field(j, width = 4) {
    const off = 4 + 2 * j;
    if (off >= this.size) return;
    const delta = this.b.readUInt16LE(this.v + off);
    if (!delta) return;
    const p = this.p + delta;
    requireValid(delta >= 4 && p + width <= this.end);
    return p;
  }

  vector(j, stride) {
    const p = this.field(j);
    if (!p) return;
    const start = p + this.b.readUInt32LE(p), count = this.b.readUInt32LE(start);
    requireValid(count <= 65536 && start + 4 + stride * count <= this.b.length);
    return { count, pos: start + 4 };
  }

  children(j) {
    const v = this.vector(j, 4);
    if (v) return Array.from({ length: v.count }, (_, i) => new Table(this.b, v.pos + 4 * i));
  }
}

export function* records(file) {
  requireValid(file.subarray(0, 8).equals(magic), "Expected FSDLOG v2");
  const scratch = Buffer.alloc(1 << 20);
  for (let a = 8; a < file.length;) {
    const stored = file.readUInt32LE(a), size = file.readUInt32LE(a + 4);
    const checksum = file.readUInt32LE(a + 8);
    a += 12;
    requireValid(stored > 0 && stored <= size && size <= (stored === size ? (16 << 20) + 273 : 4 << 20) && a + stored <= file.length, "Incomplete or invalid block");
    const bytes = file.subarray(a, a + stored);
    a += stored;
    const b = stored === size ? bytes : zstdDecompressSync(bytes, { maxOutputLength: size });
    requireValid(b.length === size && crc32(b) === checksum, "Block checksum");
    for (let p = 0; p < size;) {
      const ns = b.readBigInt64LE(p), source = b.readUInt16LE(p + 8), len = b.readUInt32LE(p + 10);
      const start = p + 18 + source, end = start + len;
      requireValid(source <= 255 && len <= 16 << 20 && end <= size);
      requireValid(crc32(b.subarray(p + 18, end), crc32(b.subarray(p, p + 14))) === b.readUInt32LE(p + 14), "Record checksum");
      const payload = b.subarray(start, end);
      const data = payload.subarray(0, 8).equals(compressed) ? unpack(payload, scratch) : payload;
      requireValid(data.toString("latin1", 4, 8) === "UISV");
      const root = new Table(data, 0), id = data[root.field(1, 1)], slot = root.field(2);
      requireValid(id && slot);
      yield { ns, id, root, table: new Table(data, slot), source: b.subarray(p + 18, start), payload };
      p = end;
    }
  }
}
