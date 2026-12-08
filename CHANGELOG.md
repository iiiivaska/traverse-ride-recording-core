# Changelog

## 0.2.1

- Vendored the Uber H3 4.2.1 C core with `-fvisibility=hidden`. Four C11 functions expose coordinate conversion, parent lookup and track-to-cells extraction.
- Streaming ZIP imports decode RFC 1952 gzip members in `activities/*.fit.gz`, `*.gpx.gz` and `*.tcx.gz` with ZIP/gzip bomb limits and libFuzzer coverage.

## 0.2.0

- Added autonomous zero-coupling C11 typed log sink (`tv_rec_log_register_sink`, `tv_rec_log_set_channel_level`, `tv_rec_log_get_channel_level`, `tv_rec_log_event_name`, `tv_rec_log_channel_name`, `tv_rec_log_key_name`, `tv_rec_log_dict_version`) with fixed `128 B` POD `tv_rec_log_record_t` records, numeric `sdk.rec.*` channels, and mandatory per-field `sensitivity = NONE|GEO|PHI|PATH` (`ADR-006`).
- Emits zero-allocation structured telemetry on WAL, parser/ZIP, anti-cheat, H3 cellset, and circle-clip paths with zero raw strings or unmasked GPS/PHI data.

## 0.1.0 — Walking Skeleton

- Implemented 1Hz durable binary WAL (`tv_rec_wal_open`, `tv_rec_wal_append_fix`, `tv_rec_wal_recover`, `tv_rec_wal_close`) with IEEE CRC32 framing, immediate `fsync`, crash tail truncation, OEM-kill gap segment splitting, and `fixtures/wal_v1_golden.bin`.
- Implemented DEM-aware segment anti-cheat state machine (`tv_rec_classify_segments`) with `tv_rec_elevation_fn` callback, downhill exemption (`< -3%`), pedal-assist safe ceiling (`<= 45 km/h`), sustained flat/uphill detection (`> 25 s`), extreme speed detection (`> 75 km/h`), short gap interpolation markers (`< 300 m`), teleport breaks (`> 300 m` / `> 90 km/h`), and stationary/accuracy drift filtering.
- Implemented 100% clean-room C++20 FIT / GPX / TCX and streaming ZIP parsers (`tv_rec_parse_*_fd`, `tv_rec_stream_zip_fd`) with built-in RFC 1951 DEFLATE inflate, zip-bomb & path-traversal/symlink guards, and `fuzz/fuzz_parsers.cpp` ASan/UBSan harness.
- Implemented versioned spatial cellset delta-varint codec (`tv_rec_cellset_encode` / `tv_rec_cellset_decode`, `fixtures/hexset_v1_golden.bin`) and analytical geometric circle clipper (`tv_rec_clip_circles`) with mid-segment split and deterministic seeded `50–150 m` trim.
- Updated Swift wrapper (`RideRecordingCore`), XCTest suite, and E2E `examples/demo-app/`.
