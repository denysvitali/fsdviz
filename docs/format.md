# Recording format

- Each payload is a `UISV` FlatBuffer, sometimes wrapped in `compdat\0` and raw LZ4.
- Root fields: 0 sequence, 1 type, 2 table, 3 apparent source clock.
- [`scripts/zurich.mjs`](../scripts/zurich.mjs) writes a complete file from scratch.

For offline sanitization and review see [Private replay review](privacy.md).

## Parking scans

- Type 29, about 40 rounds per second. Part name in table field 4, image in field 9.
- `origin_N`, `keyframe_N` — frame links to `ego`, without an image. The viewer needs them to place the paint.
- `surface_part_0000` — painted-line mask, 510 × 622 JPEG, 3.75 cm cells. Sent below about 13 km/h. Paint appears [5 % too close](scenery.md#remembered-paint).
- `dense_part_NNNN` — two or three 7.5 cm height slices, only for the **Parking scans** layer.
- The APE sends each keyframe three to four times within about 100 ms. Repeats differ only in sequence and clock.

## Map replies

- Type 200 is ours, not the APE's: a reply of the car's [map service](map-service.md), wrapped so that it travels with the drive.
- Table field 0 — the request path as sent, with its query. Field 1 — the reply body, byte for byte.
- No sequence and no clock. Older viewers count it as an unknown message.

## Files

- `.fsdv2`, little-endian. Header `FSDLOG\0\x02`, then blocks of complete records.
- Record — Unix ns (i64), source length (u16), payload length (u32), CRC-32 (u32), source, payload.
- Record CRC covers the first 14 bytes plus source and payload.
- Block header (3 × u32) — stored size, expanded size, expanded CRC-32.
- Equal sizes — raw. Otherwise Zstd.
- Normal block limits — 2 s or 4 MiB. No footer.

## Source tokens

- Source — sender `ip:port`, then optional tags. Ignore unknown keys.
- `;brake=0|1` — brake lamps or pedal. Refresh 100 ms. Expire 200 ms.
- `;state=N` — openings as decimal u16 without leading zeros.
- Poll every 200 ms. Emit changes, refresh each second, expire after 2 s.
- Bits 0–3 — LF, RF, LR, RR doors.
- Bits 4–6 — hood, liftgate, charge port. Bit 7 stays clear. APE supplies gear.
- High byte — liftgate travel (1–255). Zero means binary pose.
- `;lights=N` — exterior vehicle lights as decimal u8 without leading zeros. Emit changes, refresh every second, expire after 2.5 s. Omit when unknown (falls back to illustrative DRL, tail and low beams).
- Bit 0 (`1`) — daytime running lights. Bit 1 (`2`) — parking / tail lights. Bit 2 (`4`) — low beams. Bit 3 (`8`) — high beams. Bit 4 (`16`) — front fog lights. Bit 5 (`32`) — rear fog lights. Bits 6–7 stay clear (APE supplies gear/reverse and turn signals; `;brake=` supplies brake lamps).
- `;weather=cloud/rain/snow/depth` — the weather at the car as plain decimals: cloud cover in percent, rain in mm/h, fresh snow in cm/h, snow on the ground in cm, such as `;weather=100/1.5/0/0`. Refresh every second, expires after 2.5 s. Omit when unknown: live views then show fair weather, replays ask for it ([Weather](scenery.md#weather)).
- `;charger=generic|supercharger|wall|off` — physical cable connection. Send on changes and refresh every second. Expires after 2.5 s. Opening the flap alone does not imply a connection.
- Optional `;stalls=2/7` on the same record as `;charger=supercharger` places the connected car in the second of seven bays, counted left to right from the driver’s seat. Repeat on refresh. The viewer illustrates a straight row with standard spacing. Omit when unknown: Park then shows a few stalls for the look, the full scene just one bay. Invalid positions and counts above 64 count as unknown.
- `;omit=N` — the recorder left out N parking slices since the last such tag. The viewer does not count them as missing sequence IDs.

[Signals](signals.md) · [Map service](map-service.md) · [Viewer](viewer.md)
