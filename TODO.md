# Open work

Found in recent drives, described without their places or dates. Screenshots of real drives stay outside the repo.

## Real ground height

- [x] **Rollercoaster road.** The survey shows the mountain over a tunnel and the slope below a viaduct. Our road now keeps to [heights such a road can connect](docs/scenery.md#hillsides).
- [x] **Half a motorway under a hill.** The other carriageway rises only as far as the gap has room for a bank, and no hill comes down where the position strays in a tunnel.
- [x] **Stone towers for houses.** They stood on the hill where the raised ground had already ended. They now come down with it.
- [x] **Houses and trees on the road in a tunnel.** The position strayed out of the mapped tunnel, so the town above was drawn around the car. The [map now follows the position](docs/scenery.md#registration).
- [x] **Jumps in long tunnels.** The road ahead was taken to turn into a street above the tunnel, or below a bridge. It now goes on from [the road we are on](viewer/src/render/layers/bridges/ride.rs).
- [x] **A house or tree on the road past a tunnel.** Until GPS is back the map was up to 16 m off. It now stays on the road that leaves the tunnel, also over a bridge.
- [ ] **Jumps where the route crosses itself.** The height of our road can still change by 5 m from one field to the next there, and by up to 4 m in a few other places.

## Houses on the road

- [x] **A house stands on the road and the car drives through it.** It is built over the road, and the map has no tunnel tag there. A road that runs clean through an outline now [opens its walls](viewer/src/render/layers/buildings_mesh/passage.rs).

## Junctions

- [x] **The Car camera stays close at junctions and roundabouts.** It only framed the car. It now [pulls out and aims over the junction](viewer/src/render/camera/junction.rs), and returns smoothly.
- [x] **Some roundabouts count as a few crossings, so the view comes late.** The plain map draws the ring two-way, often in one line with a street, and only Overture's roads were searched for rings. Now [both are](viewer/src/scenery/mvt/roundabouts.rs), and [a ring that a tile border cuts](viewer/src/render/layers/street_map/arcs.rs) is joined.

## Cones and other things on the road

- [x] **Things on the road were missing.** Newer car software lists no cones, posts or barriers in `Objects`. What stands on the road still shows in the edge returns and is now drawn as [plain grey markers, boards and blocks](docs/signals.md#things-without-a-name).
- [x] **They showed up late.** The dense edge raster now confirms them between scans: 63 % are known before the car is level with them, up from 32 %. [How it was checked](docs/signals.md#things-without-a-name).
- [ ] **They have no name.** Nothing in the recordings tells a cone from anything else: not colour, size, spacing or voxels. Some may be parked cars the software doesn't track. Not yet compared with photos.

# Replay visual bugs

The audit covered five recordings, 38,499 instants at 10 Hz and 29 phone-sized Car views. Of those instants, 38,494 had a replay pose for the automated follow-up. Counts are samples before camera culling, so a single object can contribute many times. They measure consistency with the recording. They cannot establish what was physically present.

All screenshots and times below use the [synthetic Zurich street](viewer/src/log/decode/tests/replay_cases.rs). The checklist links to the original examples. The eight regression tests run in the normal suite.

| Case | Before | After |
| --- | --- | --- |
| Slow traffic | ![NO RETURNS covers the car](docs/replay-issues/crawl.jpg) | ![Unobstructed view while crawling](docs/replay-issues/crawl-fixed.jpg) |
| Cross traffic | ![Translucent box](docs/replay-issues/unknown.jpg) | ![Bus at the same instant](docs/replay-issues/bus-fixed.jpg) |
| Shifted paint | ![Broken centre stripe](docs/replay-issues/stripe.jpg) | ![Single continuous stripe](docs/replay-issues/stripe-fixed.jpg) |
| Traffic lights | ![Overlapping signal heads](docs/replay-issues/signals.jpg) | ![Two distinct housings](docs/replay-issues/signals-fixed.jpg) |
| Recycled ID | ![Two cars](docs/replay-issues/reused-id.jpg) | ![Parked car and pedestrian](docs/replay-issues/walker-fixed.jpg) |

## P1 · Misleading traffic and status

- [x] **Walker shown as a car.** Compare [17.4 s](docs/replay-issues/reused-id.jpg) and [18.4 s](docs/replay-issues/walker.jpg). [Class voting](viewer/src/analysis/settle.rs) stops at an incompatible road user, a duplicate ID, an unreachable jump or a gap. Unknown packets cannot connect two incompatible classes. Covered by `recycled_id_does_not_turn_a_walker_into_a_car`.
- [x] **Two objects claim one ID.** [Reconstruction](viewer/src/analysis/traffic_body.rs) gives priority to the reported object, including both halves of a joined truck. The reconstructed body keeps its paint and uses a free ID. Covered by `bridged_car_does_not_share_the_walkers_id`.
- [x] **Red and green appear in one housing.** At [8 s](docs/replay-issues/signals.jpg) the two indications now have separate [heads and posts](viewer/src/analysis/signals.rs). Their states and arrows travel with them. Signals only retains measured positions. Covered by `distinct_signal_heads_have_room`.
- [x] **NO RETURNS during an ordinary crawl.** At [1 s](docs/replay-issues/crawl.jpg) the empty contour no longer covers the car. In Drive the [overlay](viewer/src/render/layers/clearance.rs) limits uncertainty labels to slow corrections after Reverse. Close warnings still appear. Covered by `crawl_without_parking_status`.
- [x] **NO DATA during a seek.** A fresh contour waiting for a file read displays neither a missing-data label nor an old distance. In Reverse a missing or stale contour still shows NO DATA. Covered by `loading_is_not_missing`.

## P2 · Traffic popping and orientation

- [x] **Ghost bus.** Compare [3.8 s](docs/replay-issues/unknown.jpg) with [4.25 s](docs/replay-issues/bus.jpg). Unknown votes abstain while a class is fresh. Replay can extend two matching bus reports back through up to three seconds of continuous compatible boxes. [Unclassified objects](viewer/src/render/layers/traffic.rs) remain solid with a ground shadow. Size alone cannot establish a bus. Covered by `classified_bus_replaces_unknown`.
- [x] **Parked truck turns 180° in one frame.** Compare [13.8 s](docs/replay-issues/truck-rear.jpg) and [13.9 s](docs/replay-issues/truck-front.jpg). [Replay](viewer/src/analysis/continuity.rs) keeps the vehicle's front through an ambiguous stop or ID handoff. A new track or sustained motion can establish a different front. Covered by `stationary_truck_keeps_its_front`.

## P2 · Roads, paint and camera

- [x] **A false branch appears on a straight road.** At [9.9 s](docs/replay-issues/stripe.jpg) a 1.8 m offset jumps to 3 m for one stretch. [Adjacent bands](viewer/src/render/layers/laid/seams.rs) reconcile a displaced solid stripe only when both estimates match in both directions and stay parallel across the seam. Tests cover continuity, position, double lines, colours and a genuine fork. A recurring recorded split may still appear as a branch.
- [x] **Broad white paint flashes at a stop.** Compare [2 s](docs/replay-issues/parking.jpg) and [2.45 s](docs/replay-issues/expired.jpg). The [parking mask](viewer/src/render/layers/parking.rs) yields locally to matching stripes, retains transverse bars and separate markings, dims at night and fades at the start and end of a scan run. A stop bar fades beyond the kerb when both mapped and measured road agree. Covered by `parking_mask_keeps_stop_bars_and_unmatched_stripes` and `stop_bar_ends_at_the_kerb_when_both_roads_agree`.
- [x] **Stripes and parked vehicles beyond the kerb.** The [pavement tile](viewer/src/render/layers/laid/kerb.rs) reserves a local margin under paint and repeated aligned vehicle footprints. Cross traffic alone never creates a side street. The synthetic bus crosses a road absent from the map, so its tyres can pass over the illustrative footway. The ground and mapped paint both use the result. Nearby buildings clear the measured cars. Tests cover a turn beside an island and a single parking space.
- [x] **Car camera clips through buildings and poles.** At 9.9 s zoom out five steps on a 432 px phone. From the centre drag left 80 px and down 36 px for the [roof strips](docs/replay-issues/clipping.jpg), or right 130 px and down 32 px for the [blocked view](docs/replay-issues/occlusion.jpg). The [wall in between](viewer/src/render/shaders/buildings.wgsl) opens along the sightline (`opened`) without changing where buildings stand. Posts and lamp halos clear the car too.
- [ ] **Late scenery on a cold seek (reduced).** The [map](docs/scenery.md) now prepares nearby streets, kerbs and plantings together during paused seeks. It reuses warm tiles and allows up to 1.8 s on a cold seek. Playback never waits. In a cold Hybrid run at 9.9 s the right kerb still changed once between the first and second captures. The second and third matched in the street area. Compare the [cold view](docs/replay-issues/cold-seek.png) and [settled view](docs/replay-issues/settled-seek.png) at the right kerb. Returning to the same spot with a warm cache gave three stable views. Slow providers and distant detail can still arrive later. The wait and playback limits are covered by `a_paused_seek_waits_for_nearby_streets_but_never_blocks_playback`.

## Follow-up measurements

| Check | Before | After |
| --- | ---: | ---: |
| Nearby pedestrian and vehicle class swaps, both directions | 57 | 0 |
| Reconstructed and reported ID collisions, all ranges | 2,323 | 0 |
| Opposite signal states less than 55 cm apart horizontally and 90 cm vertically, 2–45 m ahead | 83 | 0 |
| NO RETURNS samples in Drive | 4,205 | 41 |
| Nearby reported buses rendered as blocks | 76 | 0 |
| Nearby same-class heading jumps over 160° in 0.1 s | 55 | 0 |

In 125 nearby samples, large boxes (at least 7 m long and 2.5 m tall) still lacked enough evidence for a model. They render as opaque objects. The remaining Drive labels occur during slow forward corrections after Reverse. Nearby means 0–35 m ahead and less than 10 m to either side. The heading check uses reported bodies at least 3 m long with unique IDs and a centre shift of at most 2.5 m.

## Repeat the checks

Run the tests offline from the repo root. Only the optional export writes a fixture. Map imagery in the browser can vary.

```sh
cd viewer
mise exec -- cargo test --features native --lib replay_cases
FSDVIZ_STREET_OUT=/tmp/street.fsdv2 mise exec -- cargo test --features native --lib export_street -- --ignored
cd ..
```

With the [preview server running](docs/viewer.md#screenshots), capture the synthetic cases with the default layers. For the camera check use Car mode and the drag steps above. For comparison use separate output directories with `--signals-only`, or with `--layers="-Real buildings & bridges,-Aerial imagery"`. For the cold and warm comparison start a fresh browser with `--hybrid --shots=3 9.9 1 9.91`. The last seek returns within a frame of the first and writes separate files.

```sh
mise exec -- node scripts/replay-frames.mjs http://localhost:4173/ /tmp/street.fsdv2 /tmp/street-frames \
  --phone --scale=1 --auto --full --light=Night 1 2 2.45 3.8 4.25 8 9.9 13.8 13.9 17.4 18.4
```
