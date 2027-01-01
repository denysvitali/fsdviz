# Private replay review

Use local FSDLOG v2 files outside the checkout. Run related journeys together in the same order. The tool works offline and has no publish command.

```sh
mise exec -- pnpm privacy prepare /private/new-folder /private/a.fsdv2 /private/b.fsdv2
mise exec -- pnpm privacy analyze /private/new-folder /private/a.fsdv2 /private/b.fsdv2
```

- **Prepare** creates a new owner-only folder. It protects the first and last GPS fixes and both kinds of parking target (42.9 and 42.13) from every input. It takes the longest continuous interval outside those areas, breaks on GPS gaps over one second, and trims another 5–25 seconds independently at either end. It needs at least 42 seconds before those extra cuts. Defaults are `--radius 1200` metres and `--trim 90` seconds per end. Increase either to remove more.
- **Analyze** checks each file against a fresh reconstruction using the private offsets in `cuts.json`. Keep the same Node version for byte comparisons including Zstd. It checks every record, nested field layouts, checksums, sender, sequence, time, GPS clearance and the saved report. A mismatch fails the command. Discard incomplete output after any failure.
- Open **review.html** locally. Check both routes together, including stops, speeds, engagement, conspicuous events and whether someone could infer a private location from the roads. The table samples each second. The files retain full-rate coordinates. Opening a replay with online maps can disclose its location.

The [writer](../scripts/privacy/export.mjs) starts at a fictional noon UTC, resets sequence, frame origins and object IDs, and rebuilds only motion, tracks, static objects, signals, lanes, GPS with heading, and forecast geometry and timing. This costs detail including raster paint, sign values, brake tags, map replies and navigation. See the [field guide](signals.md).

This reduces exposure. It cannot establish anonymity or detect an unmarked sensitive stop, a stale GPS fix, or a change in the meaning of numeric fields. Repeated travel, relative timing and nearby traffic can identify a trip. Keep originals, cuts, reports and candidates private. Only publish explicitly approved excerpts. Pin their SHA-256 hashes in [check-private.mjs](../scripts/check-private.mjs), label them **Real**, and keep the original files, reports and cut settings outside the repository.
