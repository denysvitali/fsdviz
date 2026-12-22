# Replay visual bugs

Start with identity, signal heads and parking status. They can change what the viewer appears to be telling the driver. All issues below are open.

Five recent, distinct recordings decoded without warnings. The audit sampled 38,499 instants at 10 Hz (about 64 minutes) and checked 29 phone-sized Car views across three of the drives in Chromium, including Hybrid at night. Counts refer to samples or transitions before camera culling. A long-lived object can contribute many samples. A disagreement with the raw class is a lead to investigate. The logs alone cannot establish what was physically there.

**Every screenshot and replay timestamp below comes from the [synthetic Zurich street](viewer/src/log/decode/tests/replay_cases.rs).** The images show the current defects. Map tiles can change. The Rust checks run offline.

| Slow traffic | Two heads look like one | Broken centre stripe |
| --- | --- | --- |
| ![Empty status covers the car at a crawl](docs/replay-issues/crawl.jpg) | ![Red and green appear on one signal](docs/replay-issues/signals.jpg) | ![A second stripe starts and ends to the left](docs/replay-issues/stripe.jpg) |

## P1 · Misleading traffic and status

- [ ] **A walker inherits a car's body.** At [17.4 s](docs/replay-issues/reused-id.jpg) only a pedestrian is reported, on the right. Replay shows two cars. By [18.4 s](docs/replay-issues/walker.jpg) the walker is visible again. [Class voting](viewer/src/analysis/settle.rs) can follow an ID across a short absence into a different road user. Reset history on an incompatible handoff while preserving ordinary box jitter. In the audit, 22 nearby vehicle bodies had a current pedestrian-class report and 35 pedestrian bodies had a vehicle report. Compare with Signals only. Test `recycled_id_does_not_turn_a_walker_into_a_car`.
- [ ] **Two objects can claim the same ID.** In the same frame the left car is [bridged](viewer/src/analysis/continuity.rs) to its return under a new ID. The old ID is already in use. Across all ranges, 2,309 ID/sample pairs contained both a reported and a bridged body. Keep reconstruction identity separate from current packet identity. Preserve the real track's selection, paint and warnings. Check [stationary reconstruction](viewer/src/analysis/parking_objects.rs) too, which shared a reported ID in 14 pairs. Test `bridged_car_does_not_share_the_walkers_id`.
- [ ] **Red and green appear in one housing.** At [8 s](docs/replay-issues/signals.jpg) two observations survive, but the [supports and heads](viewer/src/analysis/signals.rs) overlap. In 83 samples a red and green pair had centres less than 55 cm apart horizontally and 90 cm vertically, 2–45 m ahead. Check the projection as well as the 3D separation. Preserve both observations and their directions without inventing a single state. Test `distinct_signal_heads_have_room`.
- [ ] **NO RETURNS appears in ordinary traffic.** [1 s](docs/replay-issues/crawl.jpg) shows a fresh horizon-only contour. [Park assist](viewer/src/render/layers/clearance.rs) enables full labels at ≤8 km/h in Drive. This happened in 24 stretches across four drives, about 420.5 s of 895.1 s at full presence in Drive. Keep empty-state labels out of the forward view in normal queues and turns. Preserve close warnings and explicit uncertainty during parking, including Reverse. An empty ring never means clear. Test `crawl_without_parking_status`.
- [ ] **NO DATA can flash on a seek.** The same [contour lookup](viewer/src/log/model.rs) yields no sample for a missing packet and for a file read still pending. The browser showed the chip despite a fresh indexed packet. Distinguish loading from missing or stale data without carrying an old distance across a seek. Test `loading_is_not_missing` uses a cold cache.

## P2 · Traffic popping and orientation

| Ghost at 3.8 s | Bus at 4.25 s | Wrong body at 17.4 s |
| --- | --- | --- |
| ![A faint box crosses the street](docs/replay-issues/unknown.jpg) | ![The same box turns into an opaque bus](docs/replay-issues/bus.jpg) | ![Right-hand pedestrian drawn as another car](docs/replay-issues/reused-id.jpg) |

- [ ] **Ghost bus.** The [shape choice](viewer/src/analysis/traffic_body.rs) uses a [translucent block](viewer/src/render/layers/traffic.rs) for unknown objects at any size. In one recorded crossing, two large unknown boxes followed each other. The second acquired a bus class. Old unknown votes kept it translucent for almost another second. The synthetic case isolates that second track. There were 291 nearby block samples at least 7 m long and 2.5 m tall, including 53 marked lead. In 76 nearby samples a raw bus was still a block. Give sustained positive classes priority over unknown votes. Keep genuinely unclassified traffic visible without declaring every large object a bus. Test `classified_bus_replaces_unknown`.
- [ ] **Parked vehicle turns 180° in one frame.** Compare [13.8 s](docs/replay-issues/truck-rear.jpg) and [13.9 s](docs/replay-issues/truck-front.jpg). The front changes when the [two-second vote](viewer/src/analysis/settle.rs) tips. There were 55 nearby heading changes over 160° in 0.1 s with the same ID and shape, length ≥3 m and centre shift ≤2.5 m. Hold the front through ambiguous stationary reports and release on credible movement or a new track. Test `stationary_truck_keeps_its_front`.

Nearby counts use centres 0–35 m forward and less than 10 m to either side. The heading check excludes duplicated IDs and reconstructed bodies.

## P2 · Roads, paint and camera

- [ ] **A false branch appears in a straight road.** The disconnected stripe persisted with real buildings and aerial imagery off. In the [9.9 s reproduction](docs/replay-issues/stripe.jpg) one type 23 stripe shifts from 1.8 m to 3 m for a stretch. The [12 m bands](viewer/src/render/layers/laid.rs) cannot pair the estimates within 45 cm and fade them separately. The first gap is at 36 m. Reconcile continuity across bands without joining real forks. Test `solid_paint_survives_a_shifted_scan`. This reproduces the symptom. It does not establish the source of every apparent extra road.
- [ ] **Broad white paint appears and disappears at a stop.** [Parking surfaces](viewer/src/render/layers/parking.rs) are enabled by Road markings even with Parking scans off. A type 29 mask can cover the thin lines, then expire after 0.5 s. Compare [the mask at 2 s](docs/replay-issues/parking.jpg) with [the same street at 2.45 s](docs/replay-issues/expired.jpg). Check the [paint handoff](viewer/src/render/layers/road.rs) for both fitted and estimated lanes. Match overlapping lines locally and keep unique arrows and stop bars. Avoid a sudden change in brightness or width.
- [ ] **Stripes and vehicles can sit beyond the kerb.** In Hybrid, paint crossed the sidewalk and continued onto grass. In a daylight turn, a line crossed a rendered traffic island. On a narrow street the parked row overlapped the storefronts. Inspect [observed pavement](viewer/src/render/layers/pavement.rs), [mapped kerbs](viewer/src/render/shaders/aerial.wgsl) and [mapped paint suppression](viewer/src/render/shaders/street_paint.wgsl) together. Check offsets before and after tiles settle. Keep recorded objects in place and reconcile the illustrative street with them. Exact cause still open.
- [ ] **Car camera cuts into buildings.** At 9.9 s, zoom out five steps. From the centre of a 432 px wide phone view, drag left 80 px and down 36 px for [floating strips across the car](docs/replay-issues/clipping.jpg). From the initial angle drag right 130 px and down 32 px for [complete obstruction](docs/replay-issues/occlusion.jpg). The [building cut](viewer/src/render/layers/buildings_cut.rs) protects the route. Check the camera-to-car sightline too, including roofs, lamps and signal posts. Keep the car visible without deleting the whole street.
- [ ] **Scenery appears late after seeking.** In consecutive Hybrid captures, a bare verge filled with trees and a continuation of the mapped street. Separate pending tile delivery from changes in [registration](docs/scenery.md) by holding the playhead still and repeating with a warm cache. Verify the kerb and road width remain stable through the transition. Timing depends on the provider.

## Repeat the checks

Run from the repo root. The normal suite checks fixture integrity and controls. The eight ignored acceptance tests express the desired behaviour and currently fail. Remove each ignore as its fix lands. The export is a separate opt-in test.

```sh
cd viewer
mise exec -- cargo test --features native --lib replay_cases
mise exec -- cargo test --features native --lib replay_cases -- --ignored --skip export_street
FSDVIZ_STREET_OUT=/tmp/street.fsdv2 mise exec -- cargo test --features native --lib export_street -- --ignored
cd ..
```

With the [preview server running](docs/viewer.md#screenshots), capture the synthetic cases with the default layers. For the camera check use Car mode and the drag steps above. For comparison use separate output directories with `--signals-only`, or with `--layers="-Real buildings & bridges,-Aerial imagery"`. Use `--shots=3` to inspect a paused frame.

```sh
mise exec -- node scripts/replay-frames.mjs http://localhost:4173/ /tmp/street.fsdv2 /tmp/street-frames \
  --phone --scale=1 --auto --full --light=Night 1 2 2.45 3.8 4.25 8 9.9 13.8 13.9 17.4 18.4
```
