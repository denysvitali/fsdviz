# The car's map service

`QtCarTMServer` on the infotainment computer matches the car to Tesla's map. The Autopilot computer (APE) reads it through `http://192.168.90.100:8900/tm_server/…`. Replies are protobuf from [Valhalla](https://github.com/valhalla/valhalla), with Tesla's additions. Paths, field numbers and units here come from the 2026.44.3.2 binary.

fsdviz never calls it. It reads replies [stored in the recording](format.md#map-replies), so replay, Live and the AP pane work alike.

## What we read

| Path under `/tm_server/` | Message | Used |
| --- | --- | --- |
| `getMapMatchResultProto` | `MapMatchResult` | `1` type, `3` edge ID, `5` metres from GPS to the road |
| `probable_path`, `getActiveHOVSubgraph` | `HovSubgraph` | `7` `Attributes` of the roads ahead |
| `trace_attributes` | `Attributes` | `1.4` edges |

- `Edge` — `4` road class, `13` tunnel, `14` bridge, `26` ID, `31` lanes, `36` speed limit, `64` points.
- Points — `1` latitude, `2` longitude as `sfixed32`. ±90° and ±180° span ±(2³¹ − 8).
- Match type — 1 matched, 2 interpolated, 3 unmatched, 4 dead reckoning. An unmatched edge is ignored.
- The match carries an ID only. The road behind it comes from the other replies, so a recording needs both. A match counts for 2.5 s: record one at least every 2 s.

## Not there

- Street names: only their hashes.
- `distance_along_edge` (4), `side_road_status` (10) and `elevated_road_status` (11) are in the schema, but this version never fills them in. The edge's bridge flag stands in for the last one.
- Edge fields the request didn't ask for.
- Unverified on a car: that the speed limit is in km/h, as in Valhalla. 255 means none.

## Which road

Tesla's line and the mapped street are compared map to map, so a GPS error cancels out. A street within 6 m of Tesla's line, along it, and like it on a bridge or on the ground, is [ours](../viewer/src/scenery/street.rs) (`Matched`). [Registration](scenery.md#registration) then ignores the others. If none fits, it works as without a match.

The speed limit shows beside the speed, the road in the expanded motion readings.

## The mock

[`scripts/tm-server.mjs`](../scripts/tm-server.mjs) answers `getMapMatchResultProto` and `probable_path` in the same format, for hand-written roads. The [demo drive](../scripts/zurich.mjs) records its answers as often as the APE asks. Edge IDs, classes, lanes and limits there are made up.

[Recording format](format.md) · [Scenery](scenery.md) · [Viewer](viewer.md)
