# The car's map service

`QtCarTMServer` on the infotainment computer matches the car to Tesla's map. The Autopilot computer (APE) reads it through `http://192.168.90.100:8900/tm_server/…`. Replies are protobuf from [Valhalla](https://github.com/valhalla/valhalla), with Tesla's additions. Paths, field numbers and units here come from the 2026.44.3.2 binary.

fsdviz never calls it. It reads replies [stored in the recording](format.md#map-replies), so replay, Live and the AP pane work alike.

## What we read

| Path under `/tm_server/` | Message | Used |
| --- | --- | --- |
| `getMapMatchResultProto` | `MapMatchResult` | `1` type, `2` matched point, `3` edge ID, `5` metres from GPS to the road |
| `trace_attributes` | `Attributes` | `1.4` edges |

- `Edge` — `4` road class, `13` tunnel, `14` bridge, `26` ID, `31` lanes, `36` speed limit, `64` points.
- Points — `1` latitude, `2` longitude as `sfixed32`. ±90° and ±180° span ±(2³¹ − 8).
- Match type — 1 matched, 2 interpolated, 3 unmatched, 4 dead reckoning. An unmatched edge is ignored.
- Class, lanes and limit come from the edge with the match's ID, so a recording needs both replies. Without the edge, the matched points of the 3 s around trace the road's line for registration. A match counts for 2.5 s: record one at least every 2 s.

## What a car sends

Seen in recordings:

- `getMapMatchResultProto` — about 110 bytes, once a second. The matched point (`2`) lies within 0.3 m of the edge's points.
- `getActiveHOVSubgraph`, then `trace_attributes`, then `trace_attributes?type=main` — only when the APE wants a new region, which can be once in 30 minutes. A city's graph has over 2000 edges in 400 kB. The first carries no `Attributes` (`7`) there, only how the edges connect.
- `?type=main` repeats some of those edges with an ID but no points, class or limit. Edges without points are ignored.

Record the matches and the plain `trace_attributes`. The others aren't read. **Repeat the last `trace_attributes` at the start of every file**, or it has no speed limits.

A loaded recording keeps only the edges the car was on, Live the newest 4096.

## Not there

- Street names: only their hashes.
- `distance_along_edge` (4), `side_road_status` (10) and `elevated_road_status` (11) are in the schema, but this version never fills them in. The edge's bridge flag stands in for the last one.
- Edge fields the request didn't ask for.
- A speed limit on every road: it is often 0 (unknown), on most motorway edges too. The others are km/h, as in Valhalla. 255 means none.

## Which road

Tesla's line and the mapped street are compared map to map, so a GPS error cancels out. A street within 6 m of Tesla's line, along it, and like it on a bridge or on the ground, is [ours](../viewer/src/scenery/street.rs) (`Matched`). [Registration](scenery.md#registration) then ignores the others. If none fits, it works as without a match.

The speed limit shows beside the speed, the road in the expanded motion readings.

## The mock

[`scripts/tm-server.mjs`](../scripts/tm-server.mjs) answers `getMapMatchResultProto` and `trace_attributes` in the same format, for hand-written roads. The [demo drive](../scripts/zurich.mjs) records its answers as often as the APE asks. Edge IDs, classes, lanes and limits there are made up.

[Recording format](format.md) · [Scenery](scenery.md) · [Viewer](viewer.md)
