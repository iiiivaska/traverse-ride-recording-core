# `ride-recording-core` C11 ABI Contract (`tv_rec_core.h`)

- **ABI Version**: `TV_REC_CORE_ABI_VERSION = 1u`
- **H3 Major Pin**: `TV_REC_H3_PIN_MAJOR = 4u`
- **Export Prefix**: `tv_rec_*` (compiled with `-fvisibility=hidden`; public symbols marked `TV_REC_API`)
- **Exception Boundary**: Zero C++ exceptions cross the C11 ABI.

## Public Symbols (`v1.0.0`)

### ABI & Allocator

| Symbol | Signature | Semantics |
| --- | --- | --- |
| `tv_rec_abi_version` | `uint32_t tv_rec_abi_version(void)` | Returns `TV_REC_CORE_ABI_VERSION` (`1u`). |
| `tv_rec_h3_pin_major` | `uint32_t tv_rec_h3_pin_major(void)` | Returns pinned H3 major version (`4u`). |
| `tv_rec_buffer_alloc` | `tv_rec_status_t tv_rec_buffer_alloc(size_t len, tv_rec_buffer_t* out_buf)` | Allocates a zero-initialized byte buffer owned by the SDK allocator. |
| `tv_rec_buffer_free` | `void tv_rec_buffer_free(tv_rec_buffer_t* buf)` | Frees a buffer allocated by `tv_rec_*` and resets fields to zero. |

### 1Hz Durable Binary WAL & `N-1` Recovery

| Symbol | Signature | Semantics |
| --- | --- | --- |
| `tv_rec_wal_open` | `tv_rec_status_t tv_rec_wal_open(const char* path, tv_rec_wal_t** out_wal)` | Opens/creates a v1 binary WAL (`fsync` on new header; truncates corrupt crash tail on reopen). |
| `tv_rec_wal_append_fix` | `tv_rec_status_t tv_rec_wal_append_fix(tv_rec_wal_t* wal, const tv_rec_gps_fix_t* fix)` | Appends a versioned IEEE CRC32-framed GPS fix and immediately calls `fsync(fd)`. |
| `tv_rec_wal_recover` | `tv_rec_status_t tv_rec_wal_recover(const char* path, uint64_t gap_break_ms, tv_rec_wal_recovery_t* out_recovery)` | Idempotently recovers all confirmed frames, drops incomplete/corrupt tail bytes, and splits segments on OEM-kill timestamp gaps. |
| `tv_rec_wal_recovery_free` | `void tv_rec_wal_recovery_free(tv_rec_wal_recovery_t* recovery)` | Frees recovered fix array and zeroes struct fields. |
| `tv_rec_wal_close` | `tv_rec_status_t tv_rec_wal_close(tv_rec_wal_t* wal)` | Flushes (`fsync`), closes descriptor, and frees handle. |

### Segment Anti-Cheat State Machine

| Symbol | Signature | Semantics |
| --- | --- | --- |
| `tv_rec_classify_segments` | `tv_rec_status_t tv_rec_classify_segments(const tv_rec_gps_fix_t* fixes, size_t fix_count, tv_rec_elevation_fn elevation_fn, void* elevation_ctx, tv_rec_anticheat_result_t* out_result)` | Filters stationary/low-accuracy drift and classifies segments (`CLEAN`, `SUSPECTED_MOTORIZED`, `INTERPOLATED_GAP`, `BREAK_TELEPORT`, `UNVERIFIED_NO_TIMESTAMP`) using optional DEM callback with 200 m rolling-median spike rejection and 150 m rolling-window slope estimation. |
| `tv_rec_anticheat_result_free` | `void tv_rec_anticheat_result_free(tv_rec_anticheat_result_t* result)` | Releases segment and drift arrays. |

### Clean-Room FIT / GPX / TCX & Streaming ZIP Parsers

| Symbol | Signature | Semantics |
| --- | --- | --- |
| `tv_rec_parse_fit_fd` / `tv_rec_parse_fit_bytes` | `tv_rec_status_t tv_rec_parse_fit_fd(int fd, tv_rec_parsed_track_t* out_track)` | Clean-room C++20 FIT parser via TOCTOU-safe `pread(fd)`: 12/14B headers, CRC16, Definition/Data/Compressed-Timestamp, Developer Data skip, semicircle lat/lon. |
| `tv_rec_parse_gpx_fd` / `tv_rec_parse_gpx_bytes` | `tv_rec_status_t tv_rec_parse_gpx_fd(int fd, tv_rec_parsed_track_t* out_track)` | Streaming GPX parser extracting `<trkseg>` / `<trkpt>`, elevation, and ISO-8601 timestamps. |
| `tv_rec_parse_tcx_fd` / `tv_rec_parse_tcx_bytes` | `tv_rec_status_t tv_rec_parse_tcx_fd(int fd, tv_rec_parsed_track_t* out_track)` | Streaming TCX parser extracting `<Track>` / `<Trackpoint>` positions and creator metadata. |
| `tv_rec_stream_zip_fd` / `tv_rec_stream_zip_bytes` | `tv_rec_status_t tv_rec_stream_zip_fd(int fd, tv_rec_zip_entry_fn on_entry, void* user_ctx)` | Hardened streaming ZIP reader (`STORED` + clean-room RFC 1951 `DEFLATE`) enforcing `ratio <= 100:1`, `entry <= 64 MiB`, `entries <= 25000`, `total <= 2 GiB`, and rejecting `..`, leading `/`, `\`, and symlinks. |
| `tv_rec_parsed_track_free` | `void tv_rec_parsed_track_free(tv_rec_parsed_track_t* track)` | Frees parsed point array and resets metadata. |

### H3 v4.2.1, Zstandard Decompression & Mobile FFI Shim (H3 core added in SDK v0.2.1; extended in v1.0.0)

```c
tv_rec_status_t tv_rec_lat_lng_to_cell(double lat_deg, double lon_deg, int resolution, uint64_t* out_cell);
tv_rec_status_t tv_rec_cell_to_lat_lng(uint64_t cell, double* out_lat_deg, double* out_lon_deg);
tv_rec_status_t tv_rec_cell_to_parent(uint64_t cell, int parent_res, uint64_t* out_parent);
tv_rec_status_t tv_rec_grid_disk_k1(uint64_t origin_cell, uint64_t* out_cells, size_t out_capacity, size_t* out_count);
tv_rec_status_t tv_rec_track_to_cells(const tv_rec_gps_fix_t* fixes, size_t fix_count,
                                      int resolution, uint64_t** out_cells, size_t* out_count);
tv_rec_status_t tv_rec_track_to_cells_with_elevation(const tv_rec_gps_fix_t* fixes, size_t fix_count,
                                                     int resolution, int confirmed_descent,
                                                     tv_rec_elevation_fn elevation_fn, void* elevation_ctx,
                                                     uint64_t** out_cells, size_t* out_count);
tv_rec_status_t tv_rec_zstd_decompress(const uint8_t* src, size_t src_len,
                                       size_t max_out_bytes, tv_rec_buffer_t* out_buf);
tv_rec_status_t tv_rec_track_words_to_cells(const int64_t* words, size_t word_count,
                                            int resolution, int confirmed_descent,
                                            uint64_t** cells, size_t* count);
tv_rec_status_t tv_rec_import_track_words_fd(int fd, int format,
                                             tv_rec_track_words_fn emit, void* ctx);
```

Vendored Uber H3 4.2.1 internal symbols are strictly hidden (`-fvisibility=hidden` in CMake and `#pragma GCC visibility push(hidden)` in SwiftPM); only the `tv_rec_*` wrappers above are exported.

`tv_rec_lat_lng_to_cell` accepts WGS84 degrees and resolution 0–15. `tv_rec_cell_to_lat_lng` returns the cell center in degrees. `tv_rec_cell_to_parent` accepts resolutions up to the input cell resolution. `tv_rec_grid_disk_k1` (added in `v1.0.0`) returns the origin cell plus its 5 (pentagon) or 6 (hexagon) immediate H3 neighbors. Invalid coordinates, cells, resolutions or output pointers return `TV_REC_ERR_INVALID_ARG`.

`tv_rec_track_to_cells` and `tv_rec_track_to_cells_with_elevation` (added in `v1.0.0`) sample clean edges, interpolated gaps, and observed-only timeless fixes (`UNVERIFIED_NO_TIMESTAMP`) after GPS classification, returning sorted unique cell IDs. Both return `TV_REC_ERR_INVALID_ARG` when `fixes == NULL` (including `(NULL, 0)`) and `TV_REC_OK` with an empty set for a valid non-null pointer with `fix_count == 0`. When `confirmed_descent != 0`, `SUSPECTED_MOTORIZED` segments are included alongside clean segments (`USER_OVERRIDDEN_DESCENT`). Release the array with `tv_rec_cellset_free`.

`tv_rec_zstd_decompress` (added in `v1.0.0`) performs clean-room bounded RFC 8878 Zstandard frame decompression (`max_out_bytes <= 64 MiB`, verifying XXH64 content checksums when present). Release `out_buf` with `tv_rec_buffer_free`.

The mobile FFI shim in `tv_rec_mobile.h` (`tv_rec_track_words_to_cells`, `tv_rec_import_track_words_fd`) preserves timestamps and coordinate bits in fixed-width point records. FD import borrows the descriptor for the synchronous call and limits each request to 250,000 points and 1,024 tracks. ZIP imports accept FIT, GPX and TCX entries with optional RFC 1952 gzip compression. Each gzip member is checked for CRC32, original size and expansion ratio. ZIP imports skip unrelated file extensions and fail atomically at the Kotlin and Swift boundaries.

### Spatial Cellset Codec & Geometric Circle Clipper

| Symbol | Signature | Semantics |
| --- | --- | --- |
| `tv_rec_cellset_encode` | `tv_rec_status_t tv_rec_cellset_encode(const uint64_t* cell_ids, size_t count, tv_rec_buffer_t* out_encoded)` | Sorts, deduplicates, and encodes 64-bit spatial cell IDs as `[format_version=1][h3_major=4][varint(count)][delta-varints]`. |
| `tv_rec_cellset_decode` | `tv_rec_status_t tv_rec_cellset_decode(const uint8_t* data, size_t len, uint8_t* out_h3_major, uint64_t** out_cell_ids, size_t* out_count)` | Verbatim cellset decoder preserving persisted IDs without recomputation (`N-1` contract). |
| `tv_rec_cellset_free` | `void tv_rec_cellset_free(uint64_t* cell_ids)` | Frees decoded cell ID array. |
| `tv_rec_clip_circles` | `tv_rec_status_t tv_rec_clip_circles(const tv_rec_gps_fix_t* points, size_t point_count, const tv_rec_circle_t* circles, size_t circle_count, const tv_rec_clip_config_t* config, tv_rec_clipped_track_t* out_clipped)` | Analytically clips polylines on every circle entry/exit (including mid-segment pass-through), splits into distinct segments, and applies deterministic seeded `50–150 m` extra boundary trim. |
| `tv_rec_clipped_track_free` | `void tv_rec_clipped_track_free(tv_rec_clipped_track_t* clipped)` | Frees clipped track points and resets fields. |

### Zero-Coupling Typed C11 Logging (`ADR-006`, added in `v0.2.0`)

| Symbol | Signature | Semantics |
| --- | --- | --- |
| `tv_rec_log_register_sink` | `tv_rec_status_t tv_rec_log_register_sink(tv_rec_log_sink_fn fn, void* ctx)` | Registers one-time immutable process-lifetime `128 B` POD log sink strictly before creating any handle (`TV_REC_ERR_INVALID_ARG` on repeat). |
| `tv_rec_log_set_channel_level` | `void tv_rec_log_set_channel_level(uint16_t channel_id, tv_rec_log_level_t min_level)` | Atomically updates minimum log level for a numeric `sdk.rec.*` channel. |
| `tv_rec_log_get_channel_level` | `tv_rec_log_level_t tv_rec_log_get_channel_level(uint16_t channel_id)` | Reads current atomic minimum log level for a channel. |
| `tv_rec_log_event_name` | `const char* tv_rec_log_event_name(uint16_t event_id)` | Static compile-time event dictionary decoder (zero allocation, never returns `NULL`). |
| `tv_rec_log_channel_name` | `const char* tv_rec_log_channel_name(uint16_t channel_id)` | Static compile-time channel dictionary decoder (zero allocation, never returns `NULL`). |
| `tv_rec_log_key_name` | `const char* tv_rec_log_key_name(uint16_t key_id)` | Static compile-time KV key dictionary decoder (zero allocation, never returns `NULL`; fields carry `sensitivity = NONE\|GEO\|PHI\|PATH`). |
| `tv_rec_log_dict_version` | `uint16_t tv_rec_log_dict_version(void)` | Returns `TV_REC_LOG_DICT_VERSION` (`1u`). |
