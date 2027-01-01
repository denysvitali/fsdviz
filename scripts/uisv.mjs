const { max, round } = Math;
const num = (size, write) => (...v) => { const b = Buffer.alloc(size * v.length); v.forEach((x, i) => b[write](x, i * size)); return b; };
const u8 = num(1, "writeUInt8"), u16 = num(2, "writeUInt16LE"), u32 = num(4, "writeUInt32LE"), i16 = num(2, "writeInt16LE"), f64 = num(8, "writeDoubleLE");
// Millimetres are plenty, and compress far better than noise.
const floats = num(4, "writeFloatLE"), f32 = (...v) => floats(...v.map((x) => round(x * 1000) / 1000));
const vector = (count, bytes) => ({ count, bytes });
/** `fields`: index → Buffer (inline), table object, table array or vector. */
function message(root) {
  const parts = [Buffer.alloc(4), Buffer.from("UISV")];
  let size = 8;
  const emit = (b) => { parts.push(b); size += b.length; return size - b.length; };
  const link = (slot, b, offset, target) => b.writeUInt32LE(target - slot, offset);
  const table = (fields) => {
    const entries = Object.entries(fields), slots = max(-1, ...Object.keys(fields).map(Number)) + 1;
    const vt = Buffer.alloc(4 + 2 * slots), body = [Buffer.alloc(4)], refs = [];
    let length = 4;
    for (const [j, f] of entries) {
      vt.writeUInt16LE(length, 4 + 2 * j);
      const inline = Buffer.isBuffer(f) ? f : Buffer.alloc(4);
      if (inline !== f) refs.push([length, f]);
      body.push(inline); length += inline.length;
    }
    vt.writeUInt16LE(vt.length, 0); vt.writeUInt16LE(length, 2);
    emit(vt);
    const own = Buffer.concat(body), p = emit(own);
    own.writeInt32LE(vt.length, 0);
    for (const [offset, f] of refs) {
      let target;
      if (Array.isArray(f)) {
        const list = Buffer.alloc(4 + 4 * f.length);
        list.writeUInt32LE(f.length, 0); target = emit(list);
        f.forEach((c, i) => link(target + 4 + 4 * i, list, 4 + 4 * i, table(c)));
      } else if (f.bytes) target = emit(Buffer.concat([u32(f.count), f.bytes]));
      else target = table(f);
      link(p + offset, own, offset, target);
    }
    return p;
  };
  parts[0].writeUInt32LE(table(root), 0);
  return Buffer.concat(parts);
}

export { u8, u16, u32, i16, f64, f32, vector, message };
