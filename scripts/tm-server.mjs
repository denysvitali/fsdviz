// tm-server: stands in for the car's map service (QtCarTMServer) in the demo.
// It answers the requests the viewer reads, on the same paths and in the same
// protobuf messages as 2026.44.3.2, for roads written by hand.
// Fields and units: docs/map-service.md.
const { concat, from } = Buffer;

const varint = (value) => {
  const out = [];
  let v = BigInt(value);
  for (; v > 127n; v >>= 7n) out.push(Number(v & 127n) | 128);
  return from([...out, Number(v)]);
};
const uint = (field, v) => concat([varint(field << 3), varint(v)]);
const nested = (field, ...parts) => { const b = concat(parts); return concat([varint((field << 3) | 2), varint(b.length), b]); };
const four = (field, write, v) => { const b = Buffer.alloc(4); b[write](v); return concat([varint((field << 3) | 5), b]); };
const float = (field, v) => four(field, "writeFloatLE", v);
/** CompactGeoPoint: ±90° and ±180° span ±(2³¹ − 8). */
const SPAN = 2 ** 31 - 8;
const point = (field, [lat, lon]) => nested(field, four(1, "writeInt32LE", Math.round((lat / 90) * SPAN)), four(2, "writeInt32LE", Math.round((lon / 180) * SPAN)));

/** Edge. */
const edge = (r) => nested(4,
  uint(4, r.class), uint(10, 0), uint(13, r.tunnel ? 1 : 0), uint(14, r.bridge ? 1 : 0), uint(26, r.id),
  uint(31, r.lanes), uint(36, r.limit), ...r.line.map((p) => point(64, p)));

/** The nearest point of a line and its distance in metres. */
function nearest(line, [lat, lon]) {
  const north = 111_195, east = north * Math.cos((lat * Math.PI) / 180);
  let best = { off: Infinity };
  for (let i = 1; i < line.length; i++) {
    const [a, b] = [line[i - 1], line[i]].map(([y, x]) => [(x - lon) * east, (y - lat) * north]);
    const d = [b[0] - a[0], b[1] - a[1]];
    const t = Math.max(0, Math.min(1, -(a[0] * d[0] + a[1] * d[1]) / (d[0] ** 2 + d[1] ** 2)));
    const p = [a[0] + d[0] * t, a[1] + d[1] * t], off = Math.hypot(...p);
    if (off < best.off) best = { off, at: [lat + p[1] / north, lon + p[0] / east] };
  }
  return best;
}

/**
 * `roads`, in driving order: { line: [lat, lon][] in degrees, class (RoadClass),
 * lanes, limit (km/h), bridge?, tunnel? }. Returns `(path, position) → body`.
 */
export function tmServer(roads) {
  // GraphId: the edge above 25 bits of tile and level.
  const known = roads.map((r, i) => ({ ...r, id: (i + 1) * 2 ** 25 }));
  const locate = (position) => known.map((road, i) => ({ road, i, ...nearest(road.line, position) })).reduce((a, b) => (b.off < a.off ? b : a));
  const replies = {
    // MapMatchResult: MATCHED, or UNMATCHED away from every road.
    "/tm_server/getMapMatchResultProto": ({ road, off, at }) =>
      (off > 30 ? uint(1, 3) : concat([uint(1, 1), point(2, at), uint(3, road.id), float(5, off), nested(8, uint(1, road.id))])),
    // HovSubgraph: this road and the next two.
    "/tm_server/probable_path": ({ i }) => {
      const ahead = known.slice(i, i + 3);
      return concat([
        ...ahead.map((r, k) => nested(1, uint(1, r.id), uint(2, 1), uint(5, k))),
        uint(2, ahead[0].id), uint(3, ahead.at(-1).id), uint(5, 1), nested(7, nested(1, ...ahead.map(edge))),
      ]);
    },
  };
  return (path, position) => replies[path](locate(position));
}
