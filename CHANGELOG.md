# Changelog

## Unreleased (`v0.1.0` Walking Skeleton)

- Implemented 1Hz durable binary WAL (`tv_rec_wal_open`, `tv_rec_wal_append_fix`, `tv_rec_wal_recover`, `tv_rec_wal_close`) with IEEE CRC32 framing, immediate `fsync`, crash tail truncation, OEM-kill gap segment splitting, and `fixtures/wal_v1_golden.bin`.
- Implemented DEM-aware segment anti-cheat state machine (`tv_rec_classify_segments`) with `tv_rec_elevation_fn` callback, downhill exemption (`< -3%`), pedal-assist safe ceiling (`<= 45 km/h`), sustained flat/uphill detection (`> 25 s`), extreme speed detection (`> 75 km/h`), short gap interpolation markers (`< 300 m`), teleport breaks (`> 300 m` / `> 90 km/h`), and stationary/accuracy drift filtering.
- Implemented 100% clean-room C++20 FIT / GPX / TCX and streaming ZIP parsers (`tv_rec_parse_*_fd`, `tv_rec_stream_zip_fd`) with built-in RFC 1951 DEFLATE inflate, zip-bomb & path-traversal/symlink guards, and `fuzz/fuzz_parsers.cpp` ASan/UBSan harness.
- Implemented versioned spatial cellset delta-varint codec (`tv_rec_cellset_encode` / `tv_rec_cellset_decode`, `fixtures/hexset_v1_golden.bin`) and analytical geometric circle clipper (`tv_rec_clip_circles`) with mid-segment split and deterministic seeded `50–150 m` trim.
- Updated Swift wrapper (`RideRecordingCore`), XCTest suite, and E2E `examples/demo-app/`.
