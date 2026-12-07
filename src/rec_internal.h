#ifndef TV_REC_INTERNAL_H
#define TV_REC_INTERNAL_H

#include "tv_rec_core.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace traverse::rec::detail {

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

} // namespace traverse::rec::detail

#endif /* TV_REC_INTERNAL_H */
