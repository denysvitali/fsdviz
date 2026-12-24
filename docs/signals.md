# APE messages

- Open **Layers → APE messages → All fields**.
- Zero-based `type.field` notation.
- Layouts inferred from recordings. [Full field map](../assets/uisv.json).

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
- Track class and size flicker, and a vehicle's yaw can flip by half a turn. A pedestrian's yaw has only four values.
- `2.5` closest in-path index is local to the packet. Track state 1 identifies a control target independently of `2.4` headway tint.
- `2.1` static objects · `3.0` traffic lights · `24.2` parking bays.
- `Static.4` — ID of a cone, bin or post, kept while it is in view (about 110 m ahead to 30 m behind) and reused after 9 s at the earliest. Its class can change: three in ten cones start as a post. [`settle_classes`](../viewer/src/analysis/landmark_hold.rs) takes a vote per ID.
- `3.0.1` light state — 1 red, 2 green, 3 amber, 5 lit in a colour the car can't tell. 4 never occurred in four hours of driving. `Static.0` has white in that place, so it is drawn white, as on tram signals.
- `4.0` lanes — center 3, left 4, right 5, ego flag 6.
- `8.3` lane intervention.
- `23.4` forecast — forward, left, distance (cm), speed (cm/s).
- `23.14` timing — ms, heading (mrad), acceleration (cm/s²). Empty means path only.

## Unverified fields

- `9.47` first byte: 1 or 3. Both occur while engaged. Keep the code raw.
- `Track.12` bit 0: more common while the other car decelerates. This does not establish brake-lamp state. Bits 1 and 2 drive the indicators.
- `Static.3` — use estimated width, height and length only for obstacles within half to twice the corresponding model dimensions. Cones, bins and posts always have length 1 and a fixed ratio of width to height, so theirs are ignored.

## Missing road scans

- **Data sources** shows unsupported messages, gaps and sample age.
- **First raster gap** finds type 21 gaps over 1 s.
- Repeated type 23 frame IDs can hide stale paint. It expires after 500 ms.
- **Estimated road** uses lanes, motion and nearby traffic.
- **Raw raster** shows individual scans.

## Road markings

- Type 23 point groups carry white and yellow paint.
- Swiss and Liechtenstein cycle lanes can appear as broken yellow lines.
- Heuristic — curb distance at speeds below 70 km/h.
- Speed and border estimates can misclassify shoulders.

[Recording format](format.md) · [Viewer](viewer.md)
