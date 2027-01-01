# APE messages

On the website, open **Layers → APE messages**. Search by type ID or part of a name. The bars show packet counts across the recording. Drag across them to seek. **Read**, **Empty** and **Unsupported** filter the bars and packet arrows. The selected packet is the last matching one at or before the playhead. **All fields** reads that record again, including fields the scene ignores.

Pick a numeric field and press **+ Plot**. Change types to compare several signals, then use **Plots only** to watch them over the scene. Try speed (1.1), steering (1.2) and the intervention counter (31.0). Each chart has its own vertical scale. Drag to seek. Enter inclusive bounds and use the arrows to jump between matching samples. Plots scan the whole selected type, independently of the packet status filter. A scan reads the file again and may download blocks for a URL. Close the inspector to clear plots.

- Paths use zero-based type and field numbers. In `23.0[2].4[5]`, read point 5 from group 2. Enter indices from left to right. An index follows an array position, which can change identity between packets. Use Track.5 to check object IDs.
- `#0`, `#1`, … select components of packed tuples. Counts measure elements, or bytes for strings and binary data. Plots use floating point, so large 64-bit IDs can round. Read exact integers in **All fields**.
- Missing wire fields are gaps, even when a FlatBuffers reader would supply a default. Empty tables still have timestamps. Unsupported means the scene decoder didn't accept the payload. Unknown fields show inline bytes. The text view stops at about 1 MiB.
- UISV is a [FlatBuffers envelope](format.md). Its [message union](../viewer/src/log/ape.rs) and [enum mappings](../assets/uisv-enums.json) use firmware 2026.44.3.2. The [slot map](../assets/uisv.json) combines reader layouts and recording evidence. Bare types have no confirmed semantic name. An `empty` vector has no confirmed element layout.

## Channel guide

| ID | What to inspect |
| --- | --- |
| 1 VehicleState | Gear, speed, steering, acceleration, engagement and local pose. |
| 2 Objects | Moving tracks and static objects. Compare the in-path index with the current array. |
| 3 Furniture | Signal class, light state and position. |
| 4 VisionLanes | Relative lane, ego flag, center and boundary samples. |
| 6 MapData | Candidate IDs, codes and weights in 6.12. The largest finite f32 in 6.9 is an unset marker. |
| 8 LaneSupportStatus | Compare the two side states with the intervention side and type. |
| 9 DriveOnNavStatus | Navigation behavior, notices, coordinates, lane changes and intervention state. |
| 14 SmartSummon | Compass and coordinate pair. Presence alone does not imply summon is active. |
| 15 AutopilotHealth | Packed health words, RubberbandHealth and extended clip logging counters. |
| 19 FrameUpdates | Local frame IDs and their X, Y and rotation offsets. |
| 20 DebugLayer | Layer name and either floating-point XYZ or packed XY returns with color and value. |
| 21 BirdseyeLayer | Layer type, raster dimensions, frame offset, origin and compressed pixels. |
| 23 BEVPoints | Point groups, forecast geometry, speed and optional timing. |
| 24 ParkingStatus | Bay geometry and notice title and detail. |
| 25 DriveMetrics | Slot 0 is a byte when present. Its meaning is unresolved. |
| 27 BEV3D | Voxel grid dimensions, origin, color and packed runs in 27.0. |
| 29 SceneLayerPart | [Parking scans](format.md#parking-scans), transforms, part names and JPEG tiles. |
| 30 MileageMetrics | Distance counters, packed words and a byte vector. Individual trip scopes are unresolved. |
| 31 InterventionMetrics | Intervention count and two additional counters. |
| 34 SelfieCameraOccupancy | Four score matrices with seven rows. The summary shades scores by probability. |
| 35 ImageQualityIssues | 35.0 counts reported issues. An empty list gives no evidence for individual issue fields. |
| 40 RearCrossTrafficAlert | Check packet activity and table presence. No alert payload layout established. |
| 41 AutopilotUiControls | Availability, flag bytes and a three-float group at 41.15. |
| 42 FsdDestinationBehaviors | Selected and available actions, reasons, history writes and parking poses. See below. |
| 43 RouteBehaviorOverride | Empty tables establish timing only. |
| 47 RideStatus | Two list slots and a status byte at 47.27. |
| 51 AutopilotSettingOverrides | No populated override layout established. |
| 53 FsdPanelUi | Panel code at 53.0. |
| 54 ApSpeechControl | No populated speech command layout established. |
| 57 AutopilotDrivingProfilesData | Profile lists and profile code. SpeedProfileModel maps codes 1–5 to Chill, Standard, Hurry, Mad Max and Conservative. |
| 58 SelectableStreamInfo | Byte at 58.0 when present. |
| 59 Heartbeat | Compare its own sequence with the envelope sequence. |
| 60 OccupancyStatus | No populated layout established. Keep separate from the score matrices in 34. |
| 200 MapReply | Recorder-added [map service replies](map-service.md). Excluded from APE sequence accounting. |

### Destination behavior

The 2026.44.3.2 QtCarGUI FsdDestinationBehaviorModel converts the primary, secondary, reason and UI state codes separately. The secondary conversion skips wire codes 8, 9 and 13. Keep these numeric. For example, primary 1 and secondary 4 mean **Park → Park in the driveway**. Reason 3 means a saved user preference. Compare 42.0 with the available lists (1, 2), supported lists (10, 11) and show-all flag (12). A selection does not confirm the maneuver happened.

Slots 6–8 request general, behavior and pose history writes. Slot 9 is the parking pin, 13 the preferred parking pose. Both use degrees and an east-north-up heading in radians. The expanded route map shows an inferred target when both positions agree. A lone pin requires a recent GPS fix and a positive route distance long enough to reach the pin within 30 m. Conflicting positions do not supply a target.

## Vehicle

- `1.0` gear · `1.1` km/h · `1.2` steering degrees.
- `1.4` indicator — 1 left, 2 right, 3 hazards.
- `1.5` FSD engaged when 1. Match disengagements against counter `31.0`.
- `41.0` FSD can be engaged when 1. Stays 1 for minutes of manual driving.
- `9.1` behavior · `9.2` status · `9.18` lane-change state.
- `9.55` can increment while FSD stays engaged. `9.63` last intervention reason. It can persist across events.
- `1.11` local pose · `9.26` GPS radians · `14.8` compass degrees.

## Scene

- `2.0` tracks — class, highlight, pose, size, motion, ID. Lights in field 12.
- The sixth float in `Track.4` predicts clockwise rotation relative to the car. Live vehicle headings advance to the latest received pose by up to 80 ms at measured rates of 0.05–1 rad/s in either direction. Signals only keeps the reported angle.
- On traffic lights, `Furniture.10` code 2 agrees with right arrows in the static stream. Red, amber and green heads use it only when no nearby same-colour static light supplies the direction. Other codes remain unresolved.
- Track class and size flicker, and a vehicle's yaw can flip by half a turn. A pedestrian's yaw has only four values.
- `2.5` closest in-path index is local to the packet. Track state 1 identifies a control target independently of `2.4` headway tint.
- `2.1` static objects · `3.0` traffic lights · `24.2` parking bays.
- `Static.4` — ID of a cone, bin or post, kept while it is in view (about 110 m ahead to 30 m behind) and reused after 9 s at the earliest. Its class can change: three in ten cones start as a post. [`settle_classes`](../viewer/src/analysis/landmark_hold.rs) takes a vote per ID.
- Newer car software (it also sends type 21) lists no cones, posts, barriers, bins or debris in `2.1`, over more than 100 km. See [things without a name](#things-without-a-name).
- `3.0.1` light state — 1 red, 2 green, 3 amber, 5 lit in a colour the car can't tell. 4 never occurred in four hours of driving. `Static.0` has white in that place, so it is drawn white, as on tram signals.
- `4.0` lanes — center 3, left 4, right 5, ego flag 6.
- `8.3` lane intervention.
- `23.4` forecast — forward, left, distance (cm), speed (cm/s).
- `23.14` timing — ms, heading (mrad), acceleration (cm/s²). Empty means path only.

## Things without a name

What newer software no longer lists still shows in the edge returns, `20.7` of the layer `BevAgg Edges (Bev3D)`.

- Their colour is a class. Orange (`ffa500`) is on things that stand on the road and are no road user. Of the returns over 40 cm high within 14 m, only 60–72 % of the orange ones have ground off the road (channel 107) within a metre. For walls and verges it is 95–100 %, for road users 47–64 %.
- [`loose.rs`](../viewer/src/analysis/loose.rs) groups them over 12 s, if they are mostly on the road and no road user was there. The scans come 1.2 s apart, the dense edge raster (channel 38) six times as often. One scan is enough if at least 95 % of the rasters since the one before show the group too, otherwise it takes two and a quarter of the rasters. Returns within 14 m give its shape, farther ones smear it. Boxes over 6 m long are left to the [roadside](scenery.md#roadside-memory). Without this check 57 more showed on the drives below: 9 were gone at the next close look and 4 were clearly real. Nothing shows where the car itself has been, but things on its planned path do.
- Check with the hiding on the car's own way switched off, 89 minutes on five drives: 507 things, 318 of them known before the car is level with them. The car went through none of them, and through 159 of 1,014 spots 3 m to either side. Of 327 that it scanned again from within 12 m, 5 had no return left, all over 4 m to the side. At 24 a road user was tracked within 10 s, so some are vehicles that the software lost or had yet to report.
- **They have no name.** On the one recording that also lists cones, 2 orange groups the size of a cone are at a listed cone and 23 are not. Even spacing doesn't help: 1 of the 2 is in a row, and so are 2 of 28 others. The coloured points of the layer `LAGU` are no more common at cones than beside them. So things are drawn as plain grey markers, boards and blocks, never as cones. How deep a narrow one is stays unknown.
- They stay out of **Signals only**. `20.7` itself is in **Layers**.
- `27` voxels (33 cm cells) leave out what `2.1` lists, and rarely hold still. The value of each point in `20.7` is always 2. Neither helps.

## Unverified fields

- `9.47` first byte: 1 or 3. Both occur while engaged. Keep the code raw.
- `Track.12` bit 0: more common while the other car decelerates. This does not establish brake-lamp state. Bits 1 and 2 drive the indicators.
- `Static.3` — use estimated width, height and length only for obstacles within half to twice the corresponding model dimensions. Cones, bins and posts always have length 1 and a fixed ratio of width to height, so theirs are ignored.

## Missing road scans

- **Data sources** shows unsupported messages, gaps and sample age.
- **First raster gap** finds type 21 gaps over 1 s.
- Area and crossing layers can arrive before or after the pixels. Keep one pending packet of each kind for the next scan and require the same frame ID within 100 ms.
- Pair each raster with the closest type 23 observation within 100 ms. Live and default replay wait until that interval has closed.
- Repeated type 23 frame IDs can hide stale paint. It expires after 500 ms.
- **Estimated road** uses lanes, motion and nearby traffic.
- **Raw raster** shows individual scans.

## Road markings

- Where BEV paint has expired, a shared type 4 edge with style 5 on both sides can indicate a double divider. The registered road requires at least three paired observations and 70% of the weighted votes. Stripe spacing is illustrative.
- In live view and default replay, a single solid BEV trace can also hide two stripes. The viewer checks up to five recent type 4 reports at three stations 4 m apart. The usual threshold is three distinct packets and 70% agreement. Two recent votes for a double line can draw on three earlier scans at the same place to reach four votes. On bends, five unanimous votes can identify a double line within 80 cm of an isolated trace. Both exceptions stop at two conflicting reports. A second visible trace keeps its own shape.
- On white-lined roads without yellow cycle lanes, an outer type 4 edge with style 6 and a narrow strip to the kerb can indicate short white dashes. The usual threshold applies without the double-line exceptions. The 1 m dashes and gaps are illustrative.
- Two parallel lines can appear to merge in the distance. Keep their distinct near section where two recent scans resolve both for at least 12 m, with 1 to 2.5 m between them.
- Near an approach, three aligned reports of class 13 can locate a row of yield triangles. Class 11 can extend the row. Class 14 can corroborate both ends of a zebra already visible in the crossing mask.
- A live crossing needs a peak above 128 within its own connected mask. A fainter scan can still confirm the row. The mask reports a crossing area and cannot reliably distinguish long bars from pairs of short blocks, such as a cycle crossing, or from a row of triangles before a raised crossing.
- Where masks merge at a corner, the live view retries the oversized island at higher confidence. Each recovered row needs class 14 on both edges and support in another scan. A dense trace along both edges can confirm a core clipped by one more raster cell without extending the paint. A dense stretch at least 5 m straight across with a mean above 210 needs no edges, only the other scan.
- A turn towards an exit crossing can reveal a row up to 45° away from straight across. It still needs eight matching bars.
- At a long stop, a fresh mask covering at least 80% of the bars can keep a twice-confirmed row in place. It cannot move a row or bring one back after expiry. A row fitted only once can disappear after a second if a new mask is blank at every bar while the row is still at least 6 m ahead. Three such masks in succession remove any row. Traffic hid real crossings for at most two in the drives checked.
- **Signals only** uses the reported colour classes for detection points. Unknown colours stay cyan. The voxel overlay sizes each box from the reported grid and extent.
- Type 23 point groups report colour classes 1 (white) and 2 (yellow). The same white divider can get either code, so [regional rules](scenery.md) also guide the displayed colour.
- The fourth word of each point (`23.0[i].4[j]#3`) predicts how often the trace persists. About 35% of points scoring below 140 and 98% scoring at least 240 had a return within 40 cm with a similar tangent about 0.6 s later, after compensating for vehicle motion. This is an observed correlation. The viewer weights the local fit and each scan's position and style votes using the current score. It keeps weak markings and treats zero or values above 255 as unscored.
- Swiss and Liechtenstein cycle lanes can appear as broken yellow lines.
- Heuristic — curb distance at speeds below 70 km/h.
- Speed and border estimates can misclassify shoulders.

[Recording format](format.md) · [Viewer](viewer.md)
