#ifndef TV_REC_CORE_H
#define TV_REC_CORE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TV_REC_CORE_ABI_VERSION 1u
#define TV_REC_H3_PIN_MAJOR 4u

#define TV_REC_WAL_FORMAT_VERSION_V1 1u
#define TV_REC_CELLSET_FORMAT_VERSION_V1 1u

#define TV_REC_ZIP_MAX_COMPRESSION_RATIO 100ull
#define TV_REC_ZIP_MAX_ENTRY_BYTES (64ull * 1024ull * 1024ull)
#define TV_REC_ZIP_MAX_ENTRIES 25000u
#define TV_REC_ZIP_MAX_TOTAL_BYTES (2ull * 1024ull * 1024ull * 1024ull)
#define TV_REC_PARSER_MAX_FILE_BYTES (32ull * 1024ull * 1024ull)

#if defined(_WIN32) || defined(__CYGWIN__)
#  define TV_REC_API __declspec(dllexport)
#elif defined(__GNUC__) || defined(__clang__)
#  define TV_REC_API __attribute__((visibility("default")))
#else
#  define TV_REC_API
#endif

typedef enum tv_rec_status_t {
    TV_REC_OK = 0,
    TV_REC_ERR_INVALID_ARG = 1,
    TV_REC_ERR_OUT_OF_MEMORY = 2,
    TV_REC_ERR_IO = 3,
    TV_REC_ERR_CORRUPT_DATA = 4,
    TV_REC_ERR_UNSUPPORTED_VERSION = 5
} tv_rec_status_t;

typedef struct tv_rec_buffer_t {
    uint8_t* data;
    size_t len;
} tv_rec_buffer_t;

/* Core GPS fix / trackpoint representation shared across WAL, parsers, anti-cheat, and clipper. */
typedef struct tv_rec_gps_fix_t {
    int64_t timestamp_ms;        /* Unix epoch milliseconds (0 if unavailable in import) */
    double lat_deg;              /* WGS84 latitude in [-90, 90] */
    double lon_deg;              /* WGS84 longitude in [-180, 180] */
    float altitude_m;            /* Elevation in meters, or NAN if unavailable */
    float horizontal_accuracy_m; /* Horizontal accuracy in meters (>= 0; 0 if unknown in import) */
    float speed_mps;             /* Ground speed in m/s, or NAN if unavailable */
    uint32_t segment_index;      /* 0-based logical segment identifier */
    uint32_t flags;              /* Reserved bitmask */
} tv_rec_gps_fix_t;

/* -------------------------------------------------------------------------- */
/* ABI & Allocator                                                            */
/* -------------------------------------------------------------------------- */

/* Returns the compiled C11 ABI version for ride-recording-core. */
TV_REC_API uint32_t tv_rec_abi_version(void);

/* Returns the pinned Uber H3 major version (4) for cross-SDK parity checks. */
TV_REC_API uint32_t tv_rec_h3_pin_major(void);

/* Allocates a zero-initialized byte buffer owned by the SDK allocator. */
TV_REC_API tv_rec_status_t tv_rec_buffer_alloc(size_t len, tv_rec_buffer_t* out_buf);

/* Releases a buffer allocated by tv_rec_* APIs and resets its fields to zero. */
TV_REC_API void tv_rec_buffer_free(tv_rec_buffer_t* buf);

/* -------------------------------------------------------------------------- */
/* 1Hz Durable Binary WAL & N-1 Crash Recovery (ADR-003 §2.3, ADR-005 §2.3)   */
/* -------------------------------------------------------------------------- */

typedef struct tv_rec_wal_t tv_rec_wal_t;

typedef struct tv_rec_wal_recovery_t {
    tv_rec_gps_fix_t* fixes;
    size_t fix_count;
    uint8_t format_version;
    uint8_t dropped_corrupt_tail; /* 1 if an incomplete/corrupt trailing crash frame was discarded */
    uint8_t reserved[2];
    uint32_t segment_count;       /* Number of distinct segments (>= 1 when fix_count > 0) */
    uint32_t gap_break_count;     /* Number of OEM-kill / timestamp gap breaks inserted */
    size_t truncated_tail_bytes;  /* Number of trailing bytes ignored after last valid CRC32 frame */
} tv_rec_wal_recovery_t;

/* Opens or creates a versioned v1 binary WAL file at `path` (fsyncs new header immediately). */
TV_REC_API tv_rec_status_t tv_rec_wal_open(const char* path, tv_rec_wal_t** out_wal);

/* Appends a single versioned CRC32-framed GPS fix and immediately fsyncs the descriptor. */
TV_REC_API tv_rec_status_t tv_rec_wal_append_fix(tv_rec_wal_t* wal, const tv_rec_gps_fix_t* fix);

/* Idempotently recovers all confirmed fixes from a WAL file (N-1 format reader).
 * `gap_break_ms`: timestamp gap threshold for segment breaks (0 uses default 30000 ms). */
TV_REC_API tv_rec_status_t tv_rec_wal_recover(
    const char* path,
    uint64_t gap_break_ms,
    tv_rec_wal_recovery_t* out_recovery
);

/* Releases memory inside a tv_rec_wal_recovery_t and resets all fields to zero. */
TV_REC_API void tv_rec_wal_recovery_free(tv_rec_wal_recovery_t* recovery);

/* Flushes and closes a WAL handle. Safe to call with NULL. */
TV_REC_API tv_rec_status_t tv_rec_wal_close(tv_rec_wal_t* wal);

/* -------------------------------------------------------------------------- */
/* Segment Anti-Cheat State Machine (ADR-003 §2.4)                            */
/* -------------------------------------------------------------------------- */

/* Optional DEM elevation lookup callback supplied by host.
 * Returns non-zero if elevation was written to `out_elevation_m`, 0 if unavailable. */
typedef int (*tv_rec_elevation_fn)(
    double lat_deg,
    double lon_deg,
    void* user_ctx,
    double* out_elevation_m
);

typedef enum tv_rec_segment_class_t {
    TV_REC_SEG_CLEAN = 0,
    TV_REC_SEG_SUSPECTED_MOTORIZED = 1,
    TV_REC_SEG_INTERPOLATED_GAP = 2,
    TV_REC_SEG_BREAK_TELEPORT = 3,
    TV_REC_SEG_DRIFT_FILTERED = 4,
    TV_REC_SEG_UNVERIFIED_NO_TIMESTAMP = 5
} tv_rec_segment_class_t;

typedef struct tv_rec_classified_segment_t {
    size_t start_index;          /* Inclusive index into input `fixes` array */
    size_t end_index;            /* Exclusive index into input `fixes` array */
    uint32_t output_segment_id;
    tv_rec_segment_class_t classification;
    double max_speed_kmh;
    double avg_grade_pct;
    double distance_m;
    int64_t duration_ms;
    uint8_t needs_interpolation; /* 1 when gap < 300m at <= 45 km/h should be interpolated */
    uint8_t reserved[7];
} tv_rec_classified_segment_t;

typedef struct tv_rec_anticheat_result_t {
    tv_rec_classified_segment_t* segments;
    size_t segment_count;
    uint8_t* point_discarded;    /* Length == point_count; 1 if discarded as stationary/accuracy drift */
    size_t point_count;
    uint32_t suspected_motorized_count;
    uint32_t teleport_break_count;
    uint32_t interpolation_gap_count;
    uint32_t drift_filtered_count;
} tv_rec_anticheat_result_t;

/* Classifies track fixes into clean, suspected motorized, interpolated gap, and teleport break
 * segments while filtering stationary/low-accuracy GPS drift. */
TV_REC_API tv_rec_status_t tv_rec_classify_segments(
    const tv_rec_gps_fix_t* fixes,
    size_t fix_count,
    tv_rec_elevation_fn elevation_fn,
    void* elevation_ctx,
    tv_rec_anticheat_result_t* out_result
);

TV_REC_API tv_rec_status_t tv_rec_lat_lng_to_cell(double lat_deg, double lon_deg, int resolution, uint64_t* out_cell);
TV_REC_API tv_rec_status_t tv_rec_cell_to_lat_lng(uint64_t cell, double* out_lat_deg, double* out_lon_deg);
TV_REC_API tv_rec_status_t tv_rec_cell_to_parent(uint64_t cell, int parent_res, uint64_t* out_parent);
TV_REC_API tv_rec_status_t tv_rec_grid_disk_k1(uint64_t origin_cell, uint64_t* out_cells,
                                               size_t out_capacity, size_t* out_count);
/* The sorted unique output belongs to the caller. Release with tv_rec_cellset_free. */
TV_REC_API tv_rec_status_t tv_rec_track_to_cells(const tv_rec_gps_fix_t* fixes, size_t fix_count,
                                                int resolution, uint64_t** out_cells, size_t* out_count);
/* Classifies track fixes with optional DEM elevation callback and returns sorted unique H3 cells.
 * confirmed_descent=1 additionally restores TV_REC_SEG_SUSPECTED_MOTORIZED segments.
 * Release output array with tv_rec_cellset_free. */
TV_REC_API tv_rec_status_t tv_rec_track_to_cells_with_elevation(
    const tv_rec_gps_fix_t* fixes,
    size_t fix_count,
    int resolution,
    int confirmed_descent,
    tv_rec_elevation_fn elevation_fn,
    void* elevation_ctx,
    uint64_t** out_cells,
    size_t* out_count
);
/* Bounded RFC 8878 Zstandard decompressor (verifies content checksum if present).
 * Release output buffer with tv_rec_buffer_free. */
TV_REC_API tv_rec_status_t tv_rec_zstd_decompress(
    const uint8_t* src,
    size_t src_len,
    size_t max_out_bytes,
    tv_rec_buffer_t* out_buf
);

/* Releases memory inside tv_rec_anticheat_result_t and resets all fields to zero. */
TV_REC_API void tv_rec_anticheat_result_free(tv_rec_anticheat_result_t* result);

/* -------------------------------------------------------------------------- */
/* Clean-Room FIT / GPX / TCX & Streaming ZIP Parsers (ADR-003 §2.4)          */
/* -------------------------------------------------------------------------- */

typedef enum tv_rec_import_format_t {
    TV_REC_FMT_UNKNOWN = 0,
    TV_REC_FMT_FIT = 1,
    TV_REC_FMT_GPX = 2,
    TV_REC_FMT_TCX = 3
} tv_rec_import_format_t;

typedef struct tv_rec_parsed_track_t {
    tv_rec_gps_fix_t* points;
    size_t point_count;
    tv_rec_import_format_t format;
    uint16_t sport_type;
    uint16_t manufacturer_id;
    uint16_t product_id;
    uint16_t reserved;
    char manufacturer_name[64];
    char product_name[64];
    char track_name[128];
} tv_rec_parsed_track_t;

typedef struct tv_rec_zip_entry_info_t {
    const char* path;
    uint64_t uncompressed_size;
    uint64_t compressed_size;
    uint16_t compression_method; /* 0 = STORED, 8 = DEFLATE */
    uint16_t reserved;
} tv_rec_zip_entry_info_t;

/* Callback invoked for each validated non-directory entry in tv_rec_stream_zip_fd.
 * Return TV_REC_OK to continue, or any error code to abort streaming. */
typedef tv_rec_status_t (*tv_rec_zip_entry_fn)(
    const tv_rec_zip_entry_info_t* info,
    const uint8_t* data,
    size_t data_len,
    void* user_ctx
);

/* Clean-room FIT parser reading strictly via POSIX pread(fd) (zero TOCTOU). */
TV_REC_API tv_rec_status_t tv_rec_parse_fit_fd(int fd, tv_rec_parsed_track_t* out_track);

/* Clean-room FIT parser operating directly on an in-memory buffer. */
TV_REC_API tv_rec_status_t tv_rec_parse_fit_bytes(
    const uint8_t* data,
    size_t len,
    tv_rec_parsed_track_t* out_track
);

/* Clean-room GPX parser reading strictly via POSIX pread(fd). */
TV_REC_API tv_rec_status_t tv_rec_parse_gpx_fd(int fd, tv_rec_parsed_track_t* out_track);

/* Clean-room GPX parser operating directly on an in-memory buffer. */
TV_REC_API tv_rec_status_t tv_rec_parse_gpx_bytes(
    const uint8_t* data,
    size_t len,
    tv_rec_parsed_track_t* out_track
);

/* Clean-room TCX parser reading strictly via POSIX pread(fd). */
TV_REC_API tv_rec_status_t tv_rec_parse_tcx_fd(int fd, tv_rec_parsed_track_t* out_track);

/* Clean-room TCX parser operating directly on an in-memory buffer. */
TV_REC_API tv_rec_status_t tv_rec_parse_tcx_bytes(
    const uint8_t* data,
    size_t len,
    tv_rec_parsed_track_t* out_track
);

/* Hardened streaming ZIP reader via POSIX pread(fd):
 * Enforces ratio <= 100:1, entry <= 64 MiB, entries <= 25000, total <= 2 GiB,
 * and rejects path traversal ('..', leading '/', '\') and symlinks. */
TV_REC_API tv_rec_status_t tv_rec_stream_zip_fd(
    int fd,
    tv_rec_zip_entry_fn on_entry,
    void* user_ctx
);

/* Hardened streaming ZIP reader operating directly on an in-memory buffer. */
TV_REC_API tv_rec_status_t tv_rec_stream_zip_bytes(
    const uint8_t* data,
    size_t len,
    tv_rec_zip_entry_fn on_entry,
    void* user_ctx
);

/* Releases memory inside tv_rec_parsed_track_t and resets all fields to zero. */
TV_REC_API void tv_rec_parsed_track_free(tv_rec_parsed_track_t* track);

/* -------------------------------------------------------------------------- */
/* Spatial Grid Cellset Codec (ADR-003 §2.2, ADR-005 §2.3)                    */
/* -------------------------------------------------------------------------- */

/* Encodes 64-bit spatial cell IDs as:
 *   [format_version=1][h3_major=4][varint(count)][delta-varint payload]
 * Sorts ascending and deduplicates input cell IDs. */
TV_REC_API tv_rec_status_t tv_rec_cellset_encode(
    const uint64_t* cell_ids,
    size_t count,
    tv_rec_buffer_t* out_encoded
);

/* Decodes a versioned cellset blob verbatim without recomputing cell IDs. */
TV_REC_API tv_rec_status_t tv_rec_cellset_decode(
    const uint8_t* data,
    size_t len,
    uint8_t* out_h3_major,
    uint64_t** out_cell_ids,
    size_t* out_count
);

/* Releases cell ID array allocated by tv_rec_cellset_decode. */
TV_REC_API void tv_rec_cellset_free(uint64_t* cell_ids);

/* -------------------------------------------------------------------------- */
/* Domain-Neutral Geometric Circle Clipper (ADR-003 §2.5, ADR-005 §2.2)       */
/* -------------------------------------------------------------------------- */

typedef struct tv_rec_circle_t {
    double center_lat_deg;
    double center_lon_deg;
    double radius_m;
} tv_rec_circle_t;

typedef struct tv_rec_clip_config_t {
    uint64_t seed;     /* Deterministic seed controlling per-export extra trim distance */
    double min_trim_m; /* Minimum extra boundary trim in meters (0+0 defaults to 50.0) */
    double max_trim_m; /* Maximum extra boundary trim in meters (0+0 defaults to 150.0) */
} tv_rec_clip_config_t;

typedef struct tv_rec_clipped_track_t {
    tv_rec_gps_fix_t* points;
    size_t point_count;
    uint32_t segment_count;
    uint32_t reserved;
    double applied_trim_m;
} tv_rec_clipped_track_t;

/* Clips polyline segments analytically against an array of circles on every entry/exit
 * (including mid-segment passes through a circle), splits into distinct segment indices,
 * and applies deterministic seeded extra boundary trim (default 50..150 m). */
TV_REC_API tv_rec_status_t tv_rec_clip_circles(
    const tv_rec_gps_fix_t* points,
    size_t point_count,
    const tv_rec_circle_t* circles,
    size_t circle_count,
    const tv_rec_clip_config_t* config,
    tv_rec_clipped_track_t* out_clipped
);

/* Releases memory inside tv_rec_clipped_track_t and resets all fields to zero. */
TV_REC_API void tv_rec_clipped_track_free(tv_rec_clipped_track_t* clipped);

/* -------------------------------------------------------------------------- */
/* Zero-Coupling Typed C11 Log Contract (ADR-006 §3.1)                        */
/* -------------------------------------------------------------------------- */

#define TV_REC_LOG_ABI_VERSION 1u
#define TV_REC_LOG_DICT_VERSION 1u
#define TV_REC_LOG_MAX_KV 6u

typedef enum tv_rec_log_level_t {
    TV_REC_LOG_TRACE = 0,
    TV_REC_LOG_DEBUG = 1,
    TV_REC_LOG_INFO = 2,
    TV_REC_LOG_WARN = 3,
    TV_REC_LOG_ERROR = 4,
    TV_REC_LOG_FATAL = 5,
    TV_REC_LOG_OFF = 6
} tv_rec_log_level_t;

typedef enum tv_rec_log_kv_type_t {
    TV_REC_KV_NONE = 0,
    TV_REC_KV_I64 = 1,
    TV_REC_KV_U64 = 2,
    TV_REC_KV_F64 = 3,
    TV_REC_KV_BOOL = 4,
    TV_REC_KV_ENUM_U32 = 5
} tv_rec_log_kv_type_t;

typedef enum tv_rec_log_sensitivity_t {
    TV_REC_SENS_NONE = 0,
    TV_REC_SENS_GEO = 1,
    TV_REC_SENS_PHI = 2,
    TV_REC_SENS_PATH = 3
} tv_rec_log_sensitivity_t;

typedef enum tv_rec_log_channel_t {
    TV_REC_LOG_CH_WAL = 0,
    TV_REC_LOG_CH_PARSER = 1,
    TV_REC_LOG_CH_ANTICHEAT = 2,
    TV_REC_LOG_CH_H3 = 3,
    TV_REC_LOG_CH_CLIP = 4,
    TV_REC_LOG_CH_COUNT = 5
} tv_rec_log_channel_t;

typedef enum tv_rec_log_event_t {
    TV_REC_EV_UNKNOWN = 0,
    TV_REC_EV_WAL_OPEN = 1,
    TV_REC_EV_WAL_APPEND_ERR = 2,
    TV_REC_EV_WAL_FSYNC_SLOW = 3,
    TV_REC_EV_WAL_RECOVER = 4,
    TV_REC_EV_WAL_CORRUPT_TAIL = 5,
    TV_REC_EV_WAL_CLOSE = 6,
    TV_REC_EV_PARSER_TRACK = 10,
    TV_REC_EV_PARSER_REJECT = 11,
    TV_REC_EV_ZIP_ENTRY = 12,
    TV_REC_EV_ZIP_REJECT = 13,
    TV_REC_EV_ANTICHEAT_SUMMARY = 20,
    TV_REC_EV_ANTICHEAT_ANOMALY = 21,
    TV_REC_EV_H3_ENCODE = 30,
    TV_REC_EV_H3_DECODE = 31,
    TV_REC_EV_H3_DECODE_ERR = 32,
    TV_REC_EV_CLIP_APPLIED = 40
} tv_rec_log_event_t;

typedef enum tv_rec_log_key_t {
    TV_REC_KEY_NONE = 0,
    TV_REC_KEY_FORMAT_VER = 1,
    TV_REC_KEY_FSYNC_US = 2,
    TV_REC_KEY_FIX_COUNT = 3,
    TV_REC_KEY_SEG_COUNT = 4,
    TV_REC_KEY_GAP_BREAKS = 5,
    TV_REC_KEY_TRUNC_BYTES = 6,
    TV_REC_KEY_POINT_COUNT = 7,
    TV_REC_KEY_IMPORT_FMT = 8,
    TV_REC_KEY_BYTE_LEN = 9,
    TV_REC_KEY_MOTORIZED_CNT = 10,
    TV_REC_KEY_TELEPORT_CNT = 11,
    TV_REC_KEY_DRIFT_CNT = 12,
    TV_REC_KEY_CELL_COUNT = 13,
    TV_REC_KEY_H3_MAJOR = 14,
    TV_REC_KEY_CIRCLE_COUNT = 15,
    TV_REC_KEY_TRIM_M = 16,
    TV_REC_KEY_PATH_HASH = 17,
    TV_REC_KEY_SAMPLE_CELL = 18,
    TV_REC_KEY_HEART_RATE = 19
} tv_rec_log_key_t;

typedef struct tv_rec_log_kv_t {
    uint16_t key_id;
    uint8_t type;
    uint8_t sensitivity;
    uint32_t reserved;
    union {
        int64_t i64;
        uint64_t u64;
        double f64;
    } value;
} tv_rec_log_kv_t;

typedef struct tv_rec_log_record_t {
    uint32_t struct_size;
    uint16_t abi_version;
    uint16_t dict_version;
    uint16_t channel_id;
    uint16_t event_id;
    uint8_t level;
    uint8_t kv_count;
    uint16_t reserved;
    int32_t status_code;
    uint32_t tid_hash;
    uint64_t mono_ns;
    tv_rec_log_kv_t kvs[TV_REC_LOG_MAX_KV];
} tv_rec_log_record_t;

#ifdef __cplusplus
static_assert(sizeof(tv_rec_log_kv_t) == 16u, "tv_rec_log_kv_t ABI layout must stay 16 bytes");
static_assert(sizeof(tv_rec_log_record_t) == 128u, "tv_rec_log_record_t ABI layout must stay 128 bytes");
#elif defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(tv_rec_log_kv_t) == 16u, "tv_rec_log_kv_t ABI layout must stay 16 bytes");
_Static_assert(sizeof(tv_rec_log_record_t) == 128u, "tv_rec_log_record_t ABI layout must stay 128 bytes");
#endif

typedef void (*tv_rec_log_sink_fn)(const tv_rec_log_record_t* record, void* ctx);

/* INVARIANT (ADR-006 §3.1): register immutable process-lifetime sink strictly before creating any handle. */
TV_REC_API tv_rec_status_t tv_rec_log_register_sink(tv_rec_log_sink_fn fn, void* ctx);
TV_REC_API void tv_rec_log_set_channel_level(uint16_t channel_id, tv_rec_log_level_t min_level);
TV_REC_API tv_rec_log_level_t tv_rec_log_get_channel_level(uint16_t channel_id);
TV_REC_API const char* tv_rec_log_event_name(uint16_t event_id);
TV_REC_API const char* tv_rec_log_channel_name(uint16_t channel_id);
TV_REC_API const char* tv_rec_log_key_name(uint16_t key_id);
TV_REC_API uint16_t tv_rec_log_dict_version(void);

#ifdef __cplusplus
}
#endif

#endif /* TV_REC_CORE_H */
