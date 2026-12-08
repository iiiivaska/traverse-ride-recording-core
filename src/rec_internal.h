#ifndef TV_REC_INTERNAL_H
#define TV_REC_INTERNAL_H

#include "tv_rec_core.h"

#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include <vector>

namespace traverse::rec::detail {

tv_rec_status_t classified_track_cells(const tv_rec_gps_fix_t* fixes, size_t count, int resolution,
    bool confirmed_descent, tv_rec_elevation_fn elevation_fn, void* elevation_ctx,
    uint64_t** cells, size_t* cell_count);

inline constexpr double kEarthRadiusMeters = 6371008.8;
inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kDegToRad = kPi / 180.0;
inline constexpr double kRadToDeg = 180.0 / kPi;

inline bool is_valid_lat_lon(double lat_deg, double lon_deg) noexcept {
    return std::isfinite(lat_deg) && std::isfinite(lon_deg) &&
           lat_deg >= -90.0 && lat_deg <= 90.0 &&
           lon_deg >= -180.0 && lon_deg <= 180.0;
}

inline double haversine_distance_m(double lat1, double lon1, double lat2, double lon2) noexcept {
    const double dlat = (lat2 - lat1) * kDegToRad;
    const double dlon = (lon2 - lon1) * kDegToRad;
    const double rlat1 = lat1 * kDegToRad;
    const double rlat2 = lat2 * kDegToRad;
    const double sin_dlat = std::sin(dlat * 0.5);
    const double sin_dlon = std::sin(dlon * 0.5);
    const double a = sin_dlat * sin_dlat + std::cos(rlat1) * std::cos(rlat2) * sin_dlon * sin_dlon;
    const double clamped = a > 1.0 ? 1.0 : (a < 0.0 ? 0.0 : a);
    return 2.0 * kEarthRadiusMeters * std::asin(std::sqrt(clamped));
}

inline uint16_t read_u16_le(const uint8_t* p) noexcept {
    return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) |
                                 (static_cast<uint16_t>(p[1]) << 8));
}

inline uint16_t read_u16_be(const uint8_t* p) noexcept {
    return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) |
                                 static_cast<uint16_t>(p[1]));
}

inline uint32_t read_u32_le(const uint8_t* p) noexcept {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

inline uint32_t read_u32_be(const uint8_t* p) noexcept {
    return (static_cast<uint32_t>(p[0]) << 24) |
           (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) |
           static_cast<uint32_t>(p[3]);
}

inline uint64_t read_u64_le(const uint8_t* p) noexcept {
    uint64_t v = 0;
    for (int i = 0; i < 8; ++i) {
        v |= static_cast<uint64_t>(p[i]) << (i * 8);
    }
    return v;
}

inline void write_u16_le(uint8_t* p, uint16_t v) noexcept {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

inline void write_u32_le(uint8_t* p, uint32_t v) noexcept {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

inline void write_u64_le(uint8_t* p, uint64_t v) noexcept {
    for (int i = 0; i < 8; ++i) {
        p[i] = static_cast<uint8_t>((v >> (i * 8)) & 0xFFu);
    }
}

inline void write_f32_le(uint8_t* p, float v) noexcept {
    uint32_t bits = 0;
    std::memcpy(&bits, &v, sizeof(bits));
    write_u32_le(p, bits);
}

inline float read_f32_le(const uint8_t* p) noexcept {
    uint32_t bits = read_u32_le(p);
    float v = 0.0f;
    std::memcpy(&v, &bits, sizeof(v));
    return v;
}

inline void write_f64_le(uint8_t* p, double v) noexcept {
    uint64_t bits = 0;
    std::memcpy(&bits, &v, sizeof(bits));
    write_u64_le(p, bits);
}

inline double read_f64_le(const uint8_t* p) noexcept {
    uint64_t bits = read_u64_le(p);
    double v = 0.0;
    std::memcpy(&v, &bits, sizeof(v));
    return v;
}

/* IEEE 802.3 CRC32 (polynomial 0xEDB88320). */
uint32_t crc32_ieee(const uint8_t* data, size_t len) noexcept;

/* Read entire regular file from POSIX fd using pread() up to max_bytes (TOCTOU-safe). */
tv_rec_status_t read_all_pread(int fd, size_t max_bytes, std::vector<uint8_t>& out) noexcept;

/* Clean-room RFC 1951 raw DEFLATE inflate with hard byte and compression-ratio caps. */
tv_rec_status_t inflate_raw_deflate(
    const uint8_t* src,
    size_t src_len,
    size_t max_out_bytes,
    uint64_t max_ratio,
    std::vector<uint8_t>& out
) noexcept;

tv_rec_status_t inflate_gzip(const uint8_t* bytes, size_t length, size_t max_output,
                             std::vector<uint8_t>& out) noexcept;

extern std::atomic<uint8_t> g_channel_levels[TV_REC_LOG_CH_COUNT];
extern std::atomic<uint8_t> g_sink_state;

inline bool log_level_enabled(uint16_t channel_id, tv_rec_log_level_t level) noexcept {
    if (channel_id >= static_cast<uint16_t>(TV_REC_LOG_CH_COUNT)) {
        return false;
    }
    if (g_sink_state.load(std::memory_order_relaxed) != 2u) {
        return false;
    }
    return g_channel_levels[channel_id].load(std::memory_order_relaxed) <= static_cast<uint8_t>(level);
}

void log_mark_handle_created() noexcept;
uint64_t log_monotonic_boot_ns() noexcept;
uint64_t log_hash_path(const char* path) noexcept;
void log_emit_impl(
    uint16_t channel_id,
    tv_rec_log_level_t level,
    uint16_t event_id,
    int32_t status_code,
    std::initializer_list<tv_rec_log_kv_t> kvs
) noexcept;

inline tv_rec_log_kv_t kv_i64(
    uint16_t key_id,
    int64_t v,
    tv_rec_log_sensitivity_t sens = TV_REC_SENS_NONE
) noexcept {
    tv_rec_log_kv_t kv{};
    kv.key_id = key_id;
    kv.type = static_cast<uint8_t>(TV_REC_KV_I64);
    kv.sensitivity = static_cast<uint8_t>(sens);
    kv.value.i64 = v;
    return kv;
}

inline tv_rec_log_kv_t kv_u64(
    uint16_t key_id,
    uint64_t v,
    tv_rec_log_sensitivity_t sens = TV_REC_SENS_NONE
) noexcept {
    tv_rec_log_kv_t kv{};
    kv.key_id = key_id;
    kv.type = static_cast<uint8_t>(TV_REC_KV_U64);
    kv.sensitivity = static_cast<uint8_t>(sens);
    kv.value.u64 = v;
    return kv;
}

inline tv_rec_log_kv_t kv_f64(
    uint16_t key_id,
    double v,
    tv_rec_log_sensitivity_t sens = TV_REC_SENS_NONE
) noexcept {
    tv_rec_log_kv_t kv{};
    kv.key_id = key_id;
    kv.type = static_cast<uint8_t>(TV_REC_KV_F64);
    kv.sensitivity = static_cast<uint8_t>(sens);
    kv.value.f64 = v;
    return kv;
}

inline tv_rec_log_kv_t kv_bool(
    uint16_t key_id,
    bool v,
    tv_rec_log_sensitivity_t sens = TV_REC_SENS_NONE
) noexcept {
    tv_rec_log_kv_t kv{};
    kv.key_id = key_id;
    kv.type = static_cast<uint8_t>(TV_REC_KV_BOOL);
    kv.sensitivity = static_cast<uint8_t>(sens);
    kv.value.u64 = v ? 1ull : 0ull;
    return kv;
}

inline tv_rec_log_kv_t kv_enum(
    uint16_t key_id,
    uint32_t v,
    tv_rec_log_sensitivity_t sens = TV_REC_SENS_NONE
) noexcept {
    tv_rec_log_kv_t kv{};
    kv.key_id = key_id;
    kv.type = static_cast<uint8_t>(TV_REC_KV_ENUM_U32);
    kv.sensitivity = static_cast<uint8_t>(sens);
    kv.value.u64 = static_cast<uint64_t>(v);
    return kv;
}

} // namespace traverse::rec::detail

// INVARIANT (ADR-006 §3.1): checks relaxed atomic level before evaluating any arguments or sampling clock.
#define TV_REC_LOG_EMIT(ch, lvl, ev, status, ...)                                               \
    do {                                                                                        \
        if (::traverse::rec::detail::log_level_enabled((ch), (lvl))) [[unlikely]] {             \
            ::traverse::rec::detail::log_emit_impl((ch), (lvl), (ev), (status), {__VA_ARGS__}); \
        }                                                                                       \
    } while (0)

#endif /* TV_REC_INTERNAL_H */
