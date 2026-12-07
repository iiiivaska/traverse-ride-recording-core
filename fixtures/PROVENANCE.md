# Fixture Provenance Registry (`ride-recording-core`)

Every coordinate-bearing or binary test fixture published in this SDK MUST be
procedurally generated and strictly contained inside an allowlisted synthetic
bounding box. Real personal recordings and fuzz crash inputs are prohibited.

| File | Origin | Synthetic Bounding Box | Personal Data |
| --- | --- | --- | --- |
| `synthetic_berlin_loop.gpx` | Procedural synthetic test grid (Berlin Tiergarten public park) | `lat: [52.500, 52.530], lon: [13.330, 13.390]` | None |
| `wal_v1_golden.bin` | Procedurally generated WAL v1 golden binary fixture (4 fixes, 120s gap) | `lat: [52.500, 52.530], lon: [13.330, 13.390]` | None |
| `hexset_v1_golden.bin` | Procedurally generated cellset v1 golden binary fixture (5 H3 v4 Res 10 synthetic cells) | `lat: [52.500, 52.530], lon: [13.330, 13.390]` | None |
