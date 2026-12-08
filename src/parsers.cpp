#include "rec_internal.h"
#include "tv_rec_core.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <new>
#include <string>
#include <string_view>
#include <sys/stat.h>
#include <unistd.h>
#include <vector>

namespace traverse::rec::detail {

namespace {

constexpr int64_t kFitEpochUnixSec = 631065600LL; // 1989-12-31T00:00:00Z
constexpr double kFitSemicirclesToDeg = 180.0 / 2147483648.0;
constexpr int32_t kFitSint32Invalid = 0x7FFFFFFF;
constexpr uint32_t kFitUint32Invalid = 0xFFFFFFFFu;
constexpr uint16_t kFitUint16Invalid = 0xFFFFu;
constexpr size_t kMaxXmlTextBytes = 4096u;
constexpr size_t kPointChunkCapacity = 1024u;

// Chunked point storage that avoids std::vector 2x reallocation spikes and enforces the
// ADR-003 §2.4 <= 32 MiB per-file peak memory budget (raw input + chunk staging + final C array).
class BoundedPointCollector {
public:
    explicit BoundedPointCollector(size_t input_bytes) noexcept {
        if (input_bytes >= TV_REC_PARSER_MAX_FILE_BYTES) {
            max_points_ = 0u;
        } else {
            const size_t remaining = TV_REC_PARSER_MAX_FILE_BYTES - input_bytes;
            // Reserve 2x per-point budget so chunk storage + final C output array stay <= 32 MiB.
            max_points_ = remaining / (2u * sizeof(tv_rec_gps_fix_t));
        }
    }

    tv_rec_status_t push(const tv_rec_gps_fix_t& fix) noexcept {
        if (count_ >= max_points_) {
            return TV_REC_ERR_CORRUPT_DATA;
        }
        try {
            if (chunks_.empty() || chunk_used_ == kPointChunkCapacity) {
                auto* raw_chunk = static_cast<tv_rec_gps_fix_t*>(
                    std::malloc(kPointChunkCapacity * sizeof(tv_rec_gps_fix_t)));
                if (raw_chunk == nullptr) {
                    return TV_REC_ERR_OUT_OF_MEMORY;
                }
                chunks_.push_back(raw_chunk);
                chunk_used_ = 0u;
            }
            chunks_.back()[chunk_used_++] = fix;
            ++count_;
            return TV_REC_OK;
        } catch (const std::bad_alloc&) {
            return TV_REC_ERR_OUT_OF_MEMORY;
        } catch (...) {
            return TV_REC_ERR_CORRUPT_DATA;
        }
    }

    tv_rec_status_t finalize(tv_rec_gps_fix_t** out_points, size_t* out_count) noexcept {
        *out_points = nullptr;
        *out_count = 0u;
        if (count_ == 0u) {
            clear();
            return TV_REC_OK;
        }
        auto* arr = static_cast<tv_rec_gps_fix_t*>(std::calloc(count_, sizeof(tv_rec_gps_fix_t)));
        if (arr == nullptr) {
            clear();
            return TV_REC_ERR_OUT_OF_MEMORY;
        }
        size_t dst_offset = 0u;
        for (size_t c = 0; c < chunks_.size(); ++c) {
            const size_t n = (c + 1u == chunks_.size()) ? chunk_used_ : kPointChunkCapacity;
            std::memcpy(arr + dst_offset, chunks_[c], n * sizeof(tv_rec_gps_fix_t));
            dst_offset += n;
            std::free(chunks_[c]);
            chunks_[c] = nullptr;
        }
        chunks_.clear();
        chunk_used_ = 0u;
        *out_points = arr;
        *out_count = count_;
        count_ = 0u;
        return TV_REC_OK;
    }

    ~BoundedPointCollector() noexcept {
        clear();
    }

    BoundedPointCollector(const BoundedPointCollector&) = delete;
    BoundedPointCollector& operator=(const BoundedPointCollector&) = delete;

private:
    void clear() noexcept {
        for (auto* p : chunks_) {
            std::free(p);
        }
        chunks_.clear();
        chunk_used_ = 0u;
        count_ = 0u;
    }

    std::vector<tv_rec_gps_fix_t*> chunks_;
    size_t chunk_used_ = 0u;
    size_t count_ = 0u;
    size_t max_points_ = 0u;
};

void append_text_bounded(std::string& dst, const char* data, size_t len) {
    if (dst.size() >= kMaxXmlTextBytes) {
        return;
    }
    const size_t take = std::min(len, kMaxXmlTextBytes - dst.size());
    dst.append(data, take);
}

void copy_cstr_bounded(char* dst, size_t dst_cap, std::string_view src) noexcept {
    if (dst == nullptr || dst_cap == 0u) {
        return;
    }
    const size_t n = std::min(src.size(), dst_cap - 1u);
    if (n > 0u) {
        std::memcpy(dst, src.data(), n);
    }
    dst[n] = '\0';
}

uint16_t fit_crc16(const uint8_t* data, size_t len) noexcept {
    static constexpr uint16_t kCrcTable[16] = {
        0x0000u, 0xCC01u, 0xD801u, 0x1400u, 0xF001u, 0x3C00u, 0x2800u, 0xE401u,
        0xA001u, 0x6C00u, 0x7800u, 0xB401u, 0x5000u, 0x9C01u, 0x8801u, 0x4400u,
    };
    uint16_t crc = 0u;
    for (size_t i = 0; i < len; ++i) {
        uint16_t tmp = kCrcTable[crc & 0x0Fu];
        crc = static_cast<uint16_t>((crc >> 4) & 0x0FFFu);
        crc = static_cast<uint16_t>(crc ^ tmp ^ kCrcTable[data[i] & 0x0Fu]);
        tmp = kCrcTable[crc & 0x0Fu];
        crc = static_cast<uint16_t>((crc >> 4) & 0x0FFFu);
        crc = static_cast<uint16_t>(crc ^ tmp ^ kCrcTable[(data[i] >> 4) & 0x0Fu]);
    }
    return crc;
}

struct FitFieldDef {
    uint8_t num;
    uint8_t size;
    uint8_t base_type;
};

struct FitLocalDef {
    bool valid = false;
    bool big_endian = false;
    uint16_t global_msg_num = 0u;
    std::vector<FitFieldDef> fields;
    size_t dev_bytes = 0u;
};

int32_t read_fit_s32(const uint8_t* p, bool big_endian) noexcept {
    const uint32_t u = big_endian ? read_u32_be(p) : read_u32_le(p);
    int32_t s = 0;
    std::memcpy(&s, &u, sizeof(s));
    return s;
}

uint32_t read_fit_u32(const uint8_t* p, bool big_endian) noexcept {
    return big_endian ? read_u32_be(p) : read_u32_le(p);
}

uint16_t read_fit_u16(const uint8_t* p, bool big_endian) noexcept {
    return big_endian ? read_u16_be(p) : read_u16_le(p);
}

tv_rec_status_t parse_fit_impl(
    const uint8_t* data,
    size_t len,
    tv_rec_parsed_track_t* out_track
) noexcept {
    if (out_track == nullptr) {
        return TV_REC_ERR_INVALID_ARG;
    }
    std::memset(out_track, 0, sizeof(*out_track));
    if (data == nullptr || len < 12u || len > TV_REC_PARSER_MAX_FILE_BYTES) {
        return TV_REC_ERR_CORRUPT_DATA;
    }

    try {
        BoundedPointCollector points(len);
        uint16_t sport_type = 0u;
        uint16_t manufacturer_id = 0u;
        uint16_t product_id = 0u;
        std::string product_name;

        size_t pos = 0u;
        uint32_t current_segment = 0u;
        bool segment_has_points = false;

        while (pos < len) {
            if (len - pos < 12u) {
                return TV_REC_ERR_CORRUPT_DATA;
            }
            const uint8_t header_size = data[pos];
            if ((header_size != 12u && header_size != 14u) || header_size > len - pos) {
                return TV_REC_ERR_CORRUPT_DATA;
            }
            if (std::memcmp(data + pos + 8u, ".FIT", 4u) != 0) {
                return TV_REC_ERR_CORRUPT_DATA;
            }

            if (header_size == 14u) {
                const uint16_t hdr_crc = read_u16_le(data + pos + 12u);
                if (hdr_crc != 0u && hdr_crc != fit_crc16(data + pos, 12u)) {
                    return TV_REC_ERR_CORRUPT_DATA;
                }
            }

            const uint32_t data_size = read_u32_le(data + pos + 4u);
            const size_t data_start = pos + header_size;
            if (static_cast<size_t>(data_size) > len - data_start) {
                return TV_REC_ERR_CORRUPT_DATA;
            }
            const size_t data_end = data_start + static_cast<size_t>(data_size);

            if (len - data_end < 2u) {
                return TV_REC_ERR_CORRUPT_DATA;
            }
            const uint16_t file_crc = read_u16_le(data + data_end);
            const uint16_t crc_full = fit_crc16(data + pos, data_end - pos);
            const uint16_t crc_data_only = fit_crc16(data + data_start, data_size);
            if (file_crc != crc_full && file_crc != crc_data_only) {
                return TV_REC_ERR_CORRUPT_DATA;
            }

            std::array<FitLocalDef, 16> defs{};
            uint32_t last_fit_timestamp = 0u;
            bool has_fit_timestamp = false;

            size_t cur = data_start;
            while (cur < data_end) {
                const uint8_t rec_hdr = data[cur++];
                const bool is_compressed_ts = (rec_hdr & 0x80u) != 0u;
                const bool is_definition = !is_compressed_ts && ((rec_hdr & 0x40u) != 0u);

                if (is_definition) {
                    const bool has_dev_data = (rec_hdr & 0x20u) != 0u;
                    const uint8_t local_type = rec_hdr & 0x0Fu;
                    if (data_end - cur < 5u) {
                        return TV_REC_ERR_CORRUPT_DATA;
                    }
                    const uint8_t arch = data[cur + 1u];
                    if (arch != 0u && arch != 1u) {
                        return TV_REC_ERR_CORRUPT_DATA;
                    }
                    const bool big_endian = (arch == 1u);
                    const uint16_t global_msg = read_fit_u16(data + cur + 2u, big_endian);
                    const uint8_t num_fields = data[cur + 4u];
                    cur += 5u;

                    if (static_cast<size_t>(num_fields) * 3u > data_end - cur) {
                        return TV_REC_ERR_CORRUPT_DATA;
                    }

                    FitLocalDef def{};
                    def.valid = true;
                    def.big_endian = big_endian;
                    def.global_msg_num = global_msg;
                    def.fields.reserve(num_fields);
                    for (uint8_t i = 0; i < num_fields; ++i) {
                        def.fields.push_back(FitFieldDef{data[cur], data[cur + 1u], data[cur + 2u]});
                        cur += 3u;
                    }

                    if (has_dev_data) {
                        if (data_end - cur < 1u) {
                            return TV_REC_ERR_CORRUPT_DATA;
                        }
                        const uint8_t num_dev = data[cur++];
                        if (static_cast<size_t>(num_dev) * 3u > data_end - cur) {
                            return TV_REC_ERR_CORRUPT_DATA;
                        }
                        size_t dev_total = 0u;
                        for (uint8_t i = 0; i < num_dev; ++i) {
                            dev_total += static_cast<size_t>(data[cur + 1u]);
                            cur += 3u;
                        }
                        def.dev_bytes = dev_total;
                    }

                    defs[local_type] = std::move(def);
                } else {
                    const uint8_t local_type =
                        is_compressed_ts ? static_cast<uint8_t>((rec_hdr >> 5) & 0x03u)
                                         : static_cast<uint8_t>(rec_hdr & 0x0Fu);
                    const FitLocalDef& def = defs[local_type];
                    if (!def.valid) {
                        return TV_REC_ERR_CORRUPT_DATA;
                    }

                    uint32_t msg_timestamp = 0u;
                    bool has_msg_timestamp = false;
                    if (is_compressed_ts && has_fit_timestamp) {
                        const uint32_t offset5 = static_cast<uint32_t>(rec_hdr & 0x1Fu);
                        const uint32_t base_lo = last_fit_timestamp & 0x1Fu;
                        if (offset5 >= base_lo) {
                            msg_timestamp = (last_fit_timestamp & ~0x1Fu) + offset5;
                        } else {
                            msg_timestamp = (last_fit_timestamp & ~0x1Fu) + 0x20u + offset5;
                        }
                        last_fit_timestamp = msg_timestamp;
                        has_msg_timestamp = true;
                    }

                    bool has_lat = false;
                    bool has_lon = false;
                    int32_t raw_lat = 0;
                    int32_t raw_lon = 0;
                    float altitude_m = std::numeric_limits<float>::quiet_NaN();
                    float speed_mps = std::numeric_limits<float>::quiet_NaN();
                    uint8_t event_code = 0xFFu;
                    uint8_t event_type = 0xFFu;

                    for (const auto& f : def.fields) {
                        if (is_compressed_ts && f.num == 253u) {
                            // Per FIT protocol, field 253 (timestamp) is omitted from the payload
                            // when reusing a Definition with a compressed-timestamp header.
                            continue;
                        }
                        if (static_cast<size_t>(f.size) > data_end - cur) {
                            return TV_REC_ERR_CORRUPT_DATA;
                        }
                        const uint8_t* fp = data + cur;

                        if (f.num == 253u && f.size == 4u) {
                            const uint32_t ts = read_fit_u32(fp, def.big_endian);
                            if (ts != kFitUint32Invalid) {
                                msg_timestamp = ts;
                                last_fit_timestamp = ts;
                                has_fit_timestamp = true;
                                has_msg_timestamp = true;
                            }
                        } else if (def.global_msg_num == 0u) {
                            // File Id message
                            if (f.num == 1u && f.size == 2u) {
                                const uint16_t v = read_fit_u16(fp, def.big_endian);
                                if (v != kFitUint16Invalid) {
                                    manufacturer_id = v;
                                }
                            } else if (f.num == 2u && f.size == 2u) {
                                const uint16_t v = read_fit_u16(fp, def.big_endian);
                                if (v != kFitUint16Invalid) {
                                    product_id = v;
                                }
                            } else if (f.num == 8u && f.size > 0u) {
                                size_t slen = 0u;
                                while (slen < f.size && fp[slen] != 0u) {
                                    ++slen;
                                }
                                if (slen > 0u) {
                                    product_name.assign(reinterpret_cast<const char*>(fp), slen);
                                }
                            }
                        } else if (def.global_msg_num == 12u || def.global_msg_num == 18u) {
                            // Sport (msg 12, field 0) or Session (msg 18, field 5)
                            const uint8_t target_field = (def.global_msg_num == 12u) ? 0u : 5u;
                            if (f.num == target_field && f.size == 1u && fp[0] != 0xFFu) {
                                sport_type = fp[0];
                            }
                        } else if (def.global_msg_num == 20u) {
                            // Record message (coordinates, altitude, speed only)
                            if (f.num == 0u && f.size == 4u) {
                                const int32_t v = read_fit_s32(fp, def.big_endian);
                                if (v != kFitSint32Invalid) {
                                    raw_lat = v;
                                    has_lat = true;
                                }
                            } else if (f.num == 1u && f.size == 4u) {
                                const int32_t v = read_fit_s32(fp, def.big_endian);
                                if (v != kFitSint32Invalid) {
                                    raw_lon = v;
                                    has_lon = true;
                                }
                            } else if (f.num == 2u && f.size == 2u && !std::isfinite(altitude_m)) {
                                const uint16_t v = read_fit_u16(fp, def.big_endian);
                                if (v != kFitUint16Invalid) {
                                    altitude_m = static_cast<float>(static_cast<double>(v) / 5.0 - 500.0);
                                }
                            } else if (f.num == 78u && f.size == 4u) {
                                const uint32_t v = read_fit_u32(fp, def.big_endian);
                                if (v != kFitUint32Invalid) {
                                    altitude_m = static_cast<float>(static_cast<double>(v) / 5.0 - 500.0);
                                }
                            } else if (f.num == 6u && f.size == 2u && !std::isfinite(speed_mps)) {
                                const uint16_t v = read_fit_u16(fp, def.big_endian);
                                if (v != kFitUint16Invalid) {
                                    speed_mps = static_cast<float>(static_cast<double>(v) / 1000.0);
                                }
                            } else if (f.num == 73u && f.size == 4u) {
                                const uint32_t v = read_fit_u32(fp, def.big_endian);
                                if (v != kFitUint32Invalid) {
                                    speed_mps = static_cast<float>(static_cast<double>(v) / 1000.0);
                                }
                            }
                        } else if (def.global_msg_num == 21u) {
                            // Event message (timer stop/start -> segment break)
                            if (f.num == 0u && f.size == 1u) {
                                event_code = fp[0];
                            } else if (f.num == 1u && f.size == 1u) {
                                event_type = fp[0];
                            }
                        }

                        cur += static_cast<size_t>(f.size);
                    }

                    if (def.dev_bytes > data_end - cur) {
                        return TV_REC_ERR_CORRUPT_DATA;
                    }
                    cur += def.dev_bytes;

                    if (def.global_msg_num == 21u && event_code == 0u &&
                        (event_type == 1u || event_type == 4u) && segment_has_points) {
                        ++current_segment;
                        segment_has_points = false;
                    }

                    if (def.global_msg_num == 20u && has_lat && has_lon) {
                        const double lat_deg = static_cast<double>(raw_lat) * kFitSemicirclesToDeg;
                        const double lon_deg = static_cast<double>(raw_lon) * kFitSemicirclesToDeg;
                        if (!is_valid_lat_lon(lat_deg, lon_deg)) {
                            return TV_REC_ERR_CORRUPT_DATA;
                        }
                        tv_rec_gps_fix_t fix{};
                        fix.timestamp_ms = has_msg_timestamp
                                               ? (kFitEpochUnixSec + static_cast<int64_t>(msg_timestamp)) * 1000LL
                                               : 0LL;
                        fix.lat_deg = lat_deg;
                        fix.lon_deg = lon_deg;
                        fix.altitude_m = altitude_m;
                        fix.horizontal_accuracy_m = 0.0f;
                        fix.speed_mps = speed_mps;
                        fix.segment_index = current_segment;
                        const tv_rec_status_t push_st = points.push(fix);
                        if (push_st != TV_REC_OK) {
                            return push_st;
                        }
                        segment_has_points = true;
                    }
                }
            }

            pos = data_end + 2u;
        }

        const tv_rec_status_t fin_st = points.finalize(&out_track->points, &out_track->point_count);
        if (fin_st != TV_REC_OK) {
            return fin_st;
        }
        out_track->format = TV_REC_FMT_FIT;
        out_track->sport_type = sport_type;
        out_track->manufacturer_id = manufacturer_id;
        out_track->product_id = product_id;
        if (!product_name.empty()) {
            copy_cstr_bounded(out_track->product_name, sizeof(out_track->product_name), product_name);
        }
        return TV_REC_OK;
    } catch (const std::bad_alloc&) {
        return TV_REC_ERR_OUT_OF_MEMORY;
    } catch (...) {
        return TV_REC_ERR_CORRUPT_DATA;
    }
}

/* -------------------------------------------------------------------------- */
/* ISO-8601 UTC / offset timestamp parser (pure integer civil-to-days)        */
/* -------------------------------------------------------------------------- */

int64_t days_from_civil(int64_t y, unsigned m, unsigned d) noexcept {
    y -= (m <= 2u) ? 1 : 0;
    const int64_t era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = static_cast<unsigned>(y - era * 400);
    const unsigned doy = (153u * (m + (m > 2u ? -3u : 9u)) + 2u) / 5u + d - 1u;
    const unsigned doe = yoe * 365u + yoe / 4u - yoe / 100u + doy;
    return era * 146097LL + static_cast<int64_t>(doe) - 719468LL;
}

bool parse_digits(std::string_view sv, size_t pos, size_t count, int& out) noexcept {
    if (pos + count > sv.size()) {
        return false;
    }
    int v = 0;
    for (size_t i = 0; i < count; ++i) {
        const char ch = sv[pos + i];
        if (ch < '0' || ch > '9') {
            return false;
        }
        v = v * 10 + (ch - '0');
    }
    out = v;
    return true;
}

int64_t parse_iso8601_ms(std::string_view raw) noexcept {
    while (!raw.empty() && std::isspace(static_cast<unsigned char>(raw.front()))) {
        raw.remove_prefix(1);
    }
    while (!raw.empty() && std::isspace(static_cast<unsigned char>(raw.back()))) {
        raw.remove_suffix(1);
    }
    if (raw.size() < 19u) {
        return 0LL;
    }

    int year = 0, month = 0, day = 0, hour = 0, minute = 0, second = 0;
    if (!parse_digits(raw, 0, 4, year) || raw[4] != '-' ||
        !parse_digits(raw, 5, 2, month) || raw[7] != '-' ||
        !parse_digits(raw, 8, 2, day) || (raw[10] != 'T' && raw[10] != 't' && raw[10] != ' ') ||
        !parse_digits(raw, 11, 2, hour) || raw[13] != ':' ||
        !parse_digits(raw, 14, 2, minute) || raw[16] != ':' ||
        !parse_digits(raw, 17, 2, second)) {
        return 0LL;
    }
    if (month < 1 || month > 12 || day < 1 || day > 31 ||
        hour > 23 || minute > 59 || second > 60) {
        return 0LL;
    }

    size_t idx = 19u;
    int millis = 0;
    if (idx < raw.size() && raw[idx] == '.') {
        ++idx;
        int scale = 100;
        while (idx < raw.size() && raw[idx] >= '0' && raw[idx] <= '9') {
            if (scale > 0) {
                millis += (raw[idx] - '0') * scale;
                scale /= 10;
            }
            ++idx;
        }
    }

    int64_t tz_offset_sec = 0;
    if (idx < raw.size() && (raw[idx] == '+' || raw[idx] == '-')) {
        const int sign = (raw[idx] == '+') ? 1 : -1;
        ++idx;
        int tzh = 0, tzm = 0;
        if (parse_digits(raw, idx, 2, tzh)) {
            idx += 2u;
            if (idx < raw.size() && raw[idx] == ':') {
                ++idx;
            }
            (void)parse_digits(raw, idx, 2, tzm);
            tz_offset_sec = static_cast<int64_t>(sign) * (tzh * 3600LL + tzm * 60LL);
        }
    }

    const int64_t days = days_from_civil(year, static_cast<unsigned>(month), static_cast<unsigned>(day));
    const int64_t sec = days * 86400LL + hour * 3600LL + minute * 60LL + second - tz_offset_sec;
    return sec * 1000LL + millis;
}

bool parse_double_strict(std::string_view sv, double& out) noexcept {
    while (!sv.empty() && std::isspace(static_cast<unsigned char>(sv.front()))) {
        sv.remove_prefix(1);
    }
    while (!sv.empty() && std::isspace(static_cast<unsigned char>(sv.back()))) {
        sv.remove_suffix(1);
    }
    if (sv.empty() || sv.size() >= 64u) {
        return false;
    }
    char buf[64];
    std::memcpy(buf, sv.data(), sv.size());
    buf[sv.size()] = '\0';
    char* end = nullptr;
    const double val = std::strtod(buf, &end);
    if (end == buf || *end != '\0' || !std::isfinite(val)) {
        return false;
    }
    out = val;
    return true;
}

std::string_view strip_xml_prefix(std::string_view name) noexcept {
    const size_t colon = name.rfind(':');
    return (colon == std::string_view::npos)
               ? name
               : std::string_view(name.data() + colon + 1u, name.size() - (colon + 1u));
}

bool eq_ignore_case(std::string_view a, std::string_view b) noexcept {
    if (a.size() != b.size()) {
        return false;
    }
    for (size_t i = 0; i < a.size(); ++i) {
        if (std::tolower(static_cast<unsigned char>(a[i])) !=
            std::tolower(static_cast<unsigned char>(b[i]))) {
            return false;
        }
    }
    return true;
}

bool find_xml_attr(std::string_view tag_body, std::string_view attr_name, std::string_view& out_val) noexcept {
    size_t i = 0u;
    const size_t n = tag_body.size();
    // Skip tag name
    while (i < n && !std::isspace(static_cast<unsigned char>(tag_body[i]))) {
        ++i;
    }
    while (i < n) {
        while (i < n && std::isspace(static_cast<unsigned char>(tag_body[i]))) {
            ++i;
        }
        if (i >= n || tag_body[i] == '/') {
            break;
        }
        const size_t key_start = i;
        while (i < n && tag_body[i] != '=' && !std::isspace(static_cast<unsigned char>(tag_body[i]))) {
            ++i;
        }
        const std::string_view key =
            strip_xml_prefix(std::string_view(tag_body.data() + key_start, i - key_start));
        while (i < n && std::isspace(static_cast<unsigned char>(tag_body[i]))) {
            ++i;
        }
        if (i >= n || tag_body[i] != '=') {
            break;
        }
        ++i;
        while (i < n && std::isspace(static_cast<unsigned char>(tag_body[i]))) {
            ++i;
        }
        if (i >= n || (tag_body[i] != '"' && tag_body[i] != '\'')) {
            break;
        }
        const char quote = tag_body[i++];
        const size_t val_start = i;
        while (i < n && tag_body[i] != quote) {
            ++i;
        }
        if (i >= n) {
            return false;
        }
        const std::string_view val(tag_body.data() + val_start, i - val_start);
        ++i;
        if (eq_ignore_case(key, attr_name)) {
            out_val = val;
            return true;
        }
    }
    return false;
}

/* -------------------------------------------------------------------------- */
/* Clean-room GPX parser                                                      */
/* -------------------------------------------------------------------------- */

tv_rec_status_t parse_gpx_impl(
    const uint8_t* data,
    size_t len,
    tv_rec_parsed_track_t* out_track
) noexcept {
    if (out_track == nullptr) {
        return TV_REC_ERR_INVALID_ARG;
    }
    std::memset(out_track, 0, sizeof(*out_track));
    if (data == nullptr || len == 0u || len > TV_REC_PARSER_MAX_FILE_BYTES) {
        return TV_REC_ERR_CORRUPT_DATA;
    }

    try {
        const std::string_view xml(reinterpret_cast<const char*>(data), len);
        BoundedPointCollector points(len);
        bool saw_gpx_root = false;
        bool saw_gpx_close = false;
        bool in_trk = false;
        bool in_trkseg = false;
        bool in_trkpt = false;
        bool in_ele = false;
        bool in_time = false;
        bool in_trk_name = false;
        bool has_trk_name = false;
        uint32_t seg_idx = 0u;
        bool seg_started_once = false;

        tv_rec_gps_fix_t cur_pt{};
        std::string text_buf;

        size_t pos = 0u;
        while (pos < xml.size()) {
            const size_t lt = xml.find('<', pos);
            if (lt == std::string_view::npos) {
                break;
            }
            if (lt > pos && (in_ele || in_time || in_trk_name)) {
                append_text_bounded(text_buf, xml.data() + pos, lt - pos);
            }

            if (lt + 4u <= xml.size() && xml.substr(lt, 4u) == "<!--") {
                const size_t end_c = xml.find("-->", lt + 4u);
                if (end_c == std::string_view::npos) {
                    return TV_REC_ERR_CORRUPT_DATA;
                }
                pos = end_c + 3u;
                continue;
            }
            if (lt + 9u <= xml.size() && xml.substr(lt, 9u) == "<![CDATA[") {
                const size_t end_cd = xml.find("]]>", lt + 9u);
                if (end_cd == std::string_view::npos) {
                    return TV_REC_ERR_CORRUPT_DATA;
                }
                if (in_trk_name) {
                    append_text_bounded(text_buf, xml.data() + lt + 9u, end_cd - (lt + 9u));
                }
                pos = end_cd + 3u;
                continue;
            }

            const size_t gt = xml.find('>', lt + 1u);
            if (gt == std::string_view::npos) {
                return TV_REC_ERR_CORRUPT_DATA;
            }
            std::string_view tag_content = xml.substr(lt + 1u, gt - lt - 1u);
            pos = gt + 1u;

            if (tag_content.empty() || tag_content.front() == '?' || tag_content.front() == '!') {
                continue;
            }

            const bool is_closing = (tag_content.front() == '/');
            if (is_closing) {
                tag_content.remove_prefix(1);
            }
            const bool is_self_closing = !is_closing && !tag_content.empty() && (tag_content.back() == '/');
            if (is_self_closing) {
                tag_content.remove_suffix(1);
            }

            size_t name_end = 0u;
            while (name_end < tag_content.size() &&
                   !std::isspace(static_cast<unsigned char>(tag_content[name_end]))) {
                ++name_end;
            }
            const std::string_view local_name = strip_xml_prefix(tag_content.substr(0u, name_end));

            if (!is_closing) {
                if (eq_ignore_case(local_name, "gpx")) {
                    saw_gpx_root = true;
                    if (is_self_closing) {
                        saw_gpx_close = true;
                    }
                    std::string_view creator;
                    if (find_xml_attr(tag_content, "creator", creator)) {
                        copy_cstr_bounded(out_track->manufacturer_name,
                                          sizeof(out_track->manufacturer_name), creator);
                    }
                } else if (eq_ignore_case(local_name, "trk")) {
                    in_trk = !is_self_closing;
                } else if (eq_ignore_case(local_name, "name") && in_trk && !in_trkseg && !has_trk_name && !is_self_closing) {
                    in_trk_name = true;
                    text_buf.clear();
                } else if (eq_ignore_case(local_name, "trkseg")) {
                    if (seg_started_once) {
                        ++seg_idx;
                    }
                    seg_started_once = true;
                    in_trkseg = !is_self_closing;
                } else if (eq_ignore_case(local_name, "trkpt")) {
                    std::string_view lat_sv, lon_sv;
                    double lat = 0.0, lon = 0.0;
                    if (!find_xml_attr(tag_content, "lat", lat_sv) ||
                        !find_xml_attr(tag_content, "lon", lon_sv) ||
                        !parse_double_strict(lat_sv, lat) ||
                        !parse_double_strict(lon_sv, lon) ||
                        !is_valid_lat_lon(lat, lon)) {
                        return TV_REC_ERR_CORRUPT_DATA;
                    }
                    cur_pt = tv_rec_gps_fix_t{};
                    cur_pt.lat_deg = lat;
                    cur_pt.lon_deg = lon;
                    cur_pt.altitude_m = std::numeric_limits<float>::quiet_NaN();
                    cur_pt.speed_mps = std::numeric_limits<float>::quiet_NaN();
                    cur_pt.segment_index = seg_idx;
                    if (is_self_closing) {
                        const tv_rec_status_t push_st = points.push(cur_pt);
                        if (push_st != TV_REC_OK) {
                            return push_st;
                        }
                    } else {
                        in_trkpt = true;
                    }
                } else if (in_trkpt && eq_ignore_case(local_name, "ele") && !is_self_closing) {
                    in_ele = true;
                    text_buf.clear();
                } else if (in_trkpt && eq_ignore_case(local_name, "time") && !is_self_closing) {
                    in_time = true;
                    text_buf.clear();
                }
            } else {
                if (eq_ignore_case(local_name, "gpx")) {
                    saw_gpx_close = true;
                } else if (eq_ignore_case(local_name, "trk")) {
                    in_trk = false;
                } else if (eq_ignore_case(local_name, "name") && in_trk_name) {
                    copy_cstr_bounded(out_track->track_name, sizeof(out_track->track_name), text_buf);
                    in_trk_name = false;
                    has_trk_name = true;
                } else if (eq_ignore_case(local_name, "trkseg")) {
                    in_trkseg = false;
                } else if (eq_ignore_case(local_name, "ele") && in_ele) {
                    double ele = 0.0;
                    if (parse_double_strict(text_buf, ele)) {
                        cur_pt.altitude_m = static_cast<float>(ele);
                    }
                    in_ele = false;
                } else if (eq_ignore_case(local_name, "time") && in_time) {
                    cur_pt.timestamp_ms = parse_iso8601_ms(text_buf);
                    in_time = false;
                } else if (eq_ignore_case(local_name, "trkpt") && in_trkpt) {
                    const tv_rec_status_t push_st = points.push(cur_pt);
                    if (push_st != TV_REC_OK) {
                        return push_st;
                    }
                    in_trkpt = false;
                }
            }
        }

        if (!saw_gpx_root || !saw_gpx_close || in_trk || in_trkseg || in_trkpt || in_ele ||
            in_time || in_trk_name) {
            return TV_REC_ERR_CORRUPT_DATA;
        }

        const tv_rec_status_t fin_st = points.finalize(&out_track->points, &out_track->point_count);
        if (fin_st != TV_REC_OK) {
            return fin_st;
        }
        out_track->format = TV_REC_FMT_GPX;
        return TV_REC_OK;
    } catch (const std::bad_alloc&) {
        return TV_REC_ERR_OUT_OF_MEMORY;
    } catch (...) {
        return TV_REC_ERR_CORRUPT_DATA;
    }
}

/* -------------------------------------------------------------------------- */
/* Clean-room TCX parser                                                      */
/* -------------------------------------------------------------------------- */

tv_rec_status_t parse_tcx_impl(
    const uint8_t* data,
    size_t len,
    tv_rec_parsed_track_t* out_track
) noexcept {
    if (out_track == nullptr) {
        return TV_REC_ERR_INVALID_ARG;
    }
    std::memset(out_track, 0, sizeof(*out_track));
    if (data == nullptr || len == 0u || len > TV_REC_PARSER_MAX_FILE_BYTES) {
        return TV_REC_ERR_CORRUPT_DATA;
    }

    try {
        const std::string_view xml(reinterpret_cast<const char*>(data), len);
        BoundedPointCollector points(len);

        bool saw_tcx_root = false;
        bool saw_tcx_close = false;
        bool in_trackpoint = false;
        bool in_position = false;
        bool in_creator = false;
        bool in_time = false;
        bool in_lat = false;
        bool in_lon = false;
        bool in_alt = false;
        bool in_creator_name = false;

        bool has_lat = false;
        bool has_lon = false;
        uint32_t seg_idx = 0u;
        bool track_started_once = false;

        tv_rec_gps_fix_t cur_pt{};
        std::string text_buf;

        size_t pos = 0u;
        while (pos < xml.size()) {
            const size_t lt = xml.find('<', pos);
            if (lt == std::string_view::npos) {
                break;
            }
            if (lt > pos && (in_time || in_lat || in_lon || in_alt || in_creator_name)) {
                append_text_bounded(text_buf, xml.data() + pos, lt - pos);
            }

            if (lt + 4u <= xml.size() && xml.substr(lt, 4u) == "<!--") {
                const size_t end_c = xml.find("-->", lt + 4u);
                if (end_c == std::string_view::npos) {
                    return TV_REC_ERR_CORRUPT_DATA;
                }
                pos = end_c + 3u;
                continue;
            }

            const size_t gt = xml.find('>', lt + 1u);
            if (gt == std::string_view::npos) {
                return TV_REC_ERR_CORRUPT_DATA;
            }
            std::string_view tag_content = xml.substr(lt + 1u, gt - lt - 1u);
            pos = gt + 1u;

            if (tag_content.empty() || tag_content.front() == '?' || tag_content.front() == '!') {
                continue;
            }

            const bool is_closing = (tag_content.front() == '/');
            if (is_closing) {
                tag_content.remove_prefix(1);
            }
            const bool is_self_closing = !is_closing && !tag_content.empty() && (tag_content.back() == '/');
            if (is_self_closing) {
                tag_content.remove_suffix(1);
            }

            size_t name_end = 0u;
            while (name_end < tag_content.size() &&
                   !std::isspace(static_cast<unsigned char>(tag_content[name_end]))) {
                ++name_end;
            }
            const std::string_view local_name = strip_xml_prefix(tag_content.substr(0u, name_end));

            if (!is_closing) {
                if (eq_ignore_case(local_name, "TrainingCenterDatabase")) {
                    saw_tcx_root = true;
                    if (is_self_closing) {
                        saw_tcx_close = true;
                    }
                } else if (eq_ignore_case(local_name, "Activity")) {
                    std::string_view sport;
                    if (find_xml_attr(tag_content, "Sport", sport)) {
                        if (eq_ignore_case(sport, "Biking") || eq_ignore_case(sport, "Cycling")) {
                            out_track->sport_type = 2u; // Standard cycling sport code
                        }
                    }
                } else if (eq_ignore_case(local_name, "Creator")) {
                    in_creator = !is_self_closing;
                } else if (in_creator && eq_ignore_case(local_name, "Name") && !is_self_closing) {
                    in_creator_name = true;
                    text_buf.clear();
                } else if (eq_ignore_case(local_name, "Track")) {
                    if (track_started_once) {
                        ++seg_idx;
                    }
                    track_started_once = true;
                } else if (eq_ignore_case(local_name, "Trackpoint") && !is_self_closing) {
                    in_trackpoint = true;
                    has_lat = false;
                    has_lon = false;
                    cur_pt = tv_rec_gps_fix_t{};
                    cur_pt.altitude_m = std::numeric_limits<float>::quiet_NaN();
                    cur_pt.speed_mps = std::numeric_limits<float>::quiet_NaN();
                    cur_pt.segment_index = seg_idx;
                } else if (in_trackpoint && eq_ignore_case(local_name, "Position") && !is_self_closing) {
                    in_position = true;
                } else if (in_trackpoint && eq_ignore_case(local_name, "Time") && !is_self_closing) {
                    in_time = true;
                    text_buf.clear();
                } else if (in_position && eq_ignore_case(local_name, "LatitudeDegrees") && !is_self_closing) {
                    in_lat = true;
                    text_buf.clear();
                } else if (in_position && eq_ignore_case(local_name, "LongitudeDegrees") && !is_self_closing) {
                    in_lon = true;
                    text_buf.clear();
                } else if (in_trackpoint && eq_ignore_case(local_name, "AltitudeMeters") && !is_self_closing) {
                    in_alt = true;
                    text_buf.clear();
                }
            } else {
                if (eq_ignore_case(local_name, "TrainingCenterDatabase")) {
                    saw_tcx_close = true;
                } else if (eq_ignore_case(local_name, "Creator")) {
                    in_creator = false;
                } else if (eq_ignore_case(local_name, "Name") && in_creator_name) {
                    copy_cstr_bounded(out_track->product_name, sizeof(out_track->product_name), text_buf);
                    in_creator_name = false;
                } else if (eq_ignore_case(local_name, "Time") && in_time) {
                    cur_pt.timestamp_ms = parse_iso8601_ms(text_buf);
                    in_time = false;
                } else if (eq_ignore_case(local_name, "LatitudeDegrees") && in_lat) {
                    double v = 0.0;
                    if (!parse_double_strict(text_buf, v)) {
                        return TV_REC_ERR_CORRUPT_DATA;
                    }
                    cur_pt.lat_deg = v;
                    has_lat = true;
                    in_lat = false;
                } else if (eq_ignore_case(local_name, "LongitudeDegrees") && in_lon) {
                    double v = 0.0;
                    if (!parse_double_strict(text_buf, v)) {
                        return TV_REC_ERR_CORRUPT_DATA;
                    }
                    cur_pt.lon_deg = v;
                    has_lon = true;
                    in_lon = false;
                } else if (eq_ignore_case(local_name, "AltitudeMeters") && in_alt) {
                    double v = 0.0;
                    if (parse_double_strict(text_buf, v)) {
                        cur_pt.altitude_m = static_cast<float>(v);
                    }
                    in_alt = false;
                } else if (eq_ignore_case(local_name, "Position")) {
                    in_position = false;
                } else if (eq_ignore_case(local_name, "Trackpoint") && in_trackpoint) {
                    if (has_lat != has_lon) {
                        return TV_REC_ERR_CORRUPT_DATA;
                    }
                    if (has_lat && has_lon) {
                        if (!is_valid_lat_lon(cur_pt.lat_deg, cur_pt.lon_deg)) {
                            return TV_REC_ERR_CORRUPT_DATA;
                        }
                        const tv_rec_status_t push_st = points.push(cur_pt);
                        if (push_st != TV_REC_OK) {
                            return push_st;
                        }
                    }
                    in_trackpoint = false;
                }
            }
        }

        if (!saw_tcx_root || !saw_tcx_close || in_trackpoint || in_position || in_creator ||
            in_time || in_lat || in_lon || in_alt || in_creator_name) {
            return TV_REC_ERR_CORRUPT_DATA;
        }

        const tv_rec_status_t fin_st = points.finalize(&out_track->points, &out_track->point_count);
        if (fin_st != TV_REC_OK) {
            return fin_st;
        }
        out_track->format = TV_REC_FMT_TCX;
        return TV_REC_OK;
    } catch (const std::bad_alloc&) {
        return TV_REC_ERR_OUT_OF_MEMORY;
    } catch (...) {
        return TV_REC_ERR_CORRUPT_DATA;
    }
}

/* -------------------------------------------------------------------------- */
/* Hardened Streaming ZIP Reader (pread FD or in-memory span)                 */
/* -------------------------------------------------------------------------- */

struct ZipSource {
    int fd = -1;
    const uint8_t* mem = nullptr;
    uint64_t total_size = 0ull;

    bool read_exact(uint64_t offset, uint8_t* dst, size_t len) const noexcept {
        if (offset > total_size || static_cast<uint64_t>(len) > total_size - offset) {
            return false;
        }
        if (len == 0u) {
            return true;
        }
        if (mem != nullptr) {
            std::memcpy(dst, mem + static_cast<size_t>(offset), len);
            return true;
        }
        size_t done = 0u;
        while (done < len) {
            const ssize_t n = ::pread(
                fd, dst + done, len - done, static_cast<off_t>(offset + static_cast<uint64_t>(done)));
            if (n < 0) {
                if (errno == EINTR) {
                    continue;
                }
                return false;
            }
            if (n == 0) {
                return false;
            }
            done += static_cast<size_t>(n);
        }
        return true;
    }
};

bool is_safe_zip_entry_path(std::string_view path) noexcept {
    if (path.empty() || path.size() > 4096u) {
        return false;
    }
    if (path.front() == '/') {
        return false;
    }
    if (path.size() >= 2u && std::isalpha(static_cast<unsigned char>(path[0])) && path[1] == ':') {
        return false;
    }
    for (char ch : path) {
        if (ch == '\0' || ch == '\\') {
            return false;
        }
    }
    // Check every '/'-delimited component for ".."
    size_t start = 0u;
    while (start < path.size()) {
        const size_t slash = path.find('/', start);
        const size_t end = (slash == std::string_view::npos) ? path.size() : slash;
        const std::string_view seg(path.data() + start, end - start);
        if (seg == "..") {
            return false;
        }
        if (slash == std::string_view::npos) {
            break;
        }
        start = slash + 1u;
    }
    return true;
}

tv_rec_status_t stream_zip_impl(
    const ZipSource& src,
    tv_rec_zip_entry_fn on_entry,
    void* user_ctx
) noexcept {
    if (on_entry == nullptr) {
        return TV_REC_ERR_INVALID_ARG;
    }
    if (src.total_size < 22ull) {
        return TV_REC_ERR_CORRUPT_DATA;
    }

    try {
        const size_t tail_len =
            static_cast<size_t>(std::min<uint64_t>(src.total_size, 22ull + 65535ull));
        const uint64_t tail_offset = src.total_size - static_cast<uint64_t>(tail_len);
        std::vector<uint8_t> tail(tail_len);
        if (!src.read_exact(tail_offset, tail.data(), tail_len)) {
            return TV_REC_ERR_IO;
        }

        // Locate End of Central Directory (PK\x05\x06)
        size_t eocd_rel = std::string::npos;
        for (size_t i = tail_len - 22u + 1u; i-- > 0u;) {
            if (read_u32_le(tail.data() + i) == 0x06054B50u) {
                const uint16_t comment_len = read_u16_le(tail.data() + i + 20u);
                if (i + 22u + static_cast<size_t>(comment_len) == tail_len) {
                    eocd_rel = i;
                    break;
                }
            }
        }
        if (eocd_rel == std::string::npos) {
            return TV_REC_ERR_CORRUPT_DATA;
        }

        const uint8_t* eocd = tail.data() + eocd_rel;
        const uint16_t disk_num = read_u16_le(eocd + 4u);
        const uint16_t cd_disk = read_u16_le(eocd + 6u);
        const uint16_t disk_entries = read_u16_le(eocd + 8u);
        const uint16_t total_entries = read_u16_le(eocd + 10u);
        const uint32_t cd_size = read_u32_le(eocd + 12u);
        const uint32_t cd_offset = read_u32_le(eocd + 16u);

        if (disk_num != 0u || cd_disk != 0u || disk_entries != total_entries) {
            return TV_REC_ERR_CORRUPT_DATA;
        }
        if (total_entries == 0xFFFFu || cd_size == 0xFFFFFFFFu || cd_offset == 0xFFFFFFFFu) {
            return TV_REC_ERR_UNSUPPORTED_VERSION;
        }
        if (total_entries > TV_REC_ZIP_MAX_ENTRIES) {
            return TV_REC_ERR_CORRUPT_DATA;
        }
        const uint64_t eocd_abs_offset = tail_offset + static_cast<uint64_t>(eocd_rel);
        if (static_cast<uint64_t>(cd_offset) > eocd_abs_offset ||
            static_cast<uint64_t>(cd_size) > eocd_abs_offset - static_cast<uint64_t>(cd_offset)) {
            return TV_REC_ERR_CORRUPT_DATA;
        }
        // Stream Central Directory headers one entry at a time via src.read_exact (O(1) CD RAM)
        // and enforce ADR-003 §2.4 <= 32 MiB combined per-entry in-memory buffer budget.
        uint64_t running_total_uncompressed = 0ull;
        uint64_t cd_pos = 0ull;
        uint32_t seen_entries = 0u;
        const uint64_t cd_end = static_cast<uint64_t>(cd_size);

        while (cd_pos < cd_end) {
            if (seen_entries >= TV_REC_ZIP_MAX_ENTRIES) {
                return TV_REC_ERR_CORRUPT_DATA;
            }
            if (cd_end - cd_pos < 46ull) {
                return TV_REC_ERR_CORRUPT_DATA;
            }
            uint8_t h[46];
            if (!src.read_exact(static_cast<uint64_t>(cd_offset) + cd_pos, h, sizeof(h))) {
                return TV_REC_ERR_IO;
            }
            if (read_u32_le(h) != 0x02014B50u) {
                return TV_REC_ERR_CORRUPT_DATA;
            }

            const uint16_t gp_flags = read_u16_le(h + 8u);
            const uint16_t method = read_u16_le(h + 10u);
            const uint32_t expected_crc = read_u32_le(h + 16u);
            const uint32_t comp_size = read_u32_le(h + 20u);
            const uint32_t uncomp_size = read_u32_le(h + 24u);
            const uint16_t name_len = read_u16_le(h + 28u);
            const uint16_t extra_len = read_u16_le(h + 30u);
            const uint16_t comment_len = read_u16_le(h + 32u);
            const uint32_t ext_attr = read_u32_le(h + 38u);
            const uint32_t lfh_offset = read_u32_le(h + 42u);

            const uint64_t entry_hdr_total =
                46ull + static_cast<uint64_t>(name_len) + static_cast<uint64_t>(extra_len) +
                static_cast<uint64_t>(comment_len);
            if (entry_hdr_total > cd_end - cd_pos || name_len == 0u || name_len > 4096u) {
                return TV_REC_ERR_CORRUPT_DATA;
            }

            std::string entry_path(name_len, '\0');
            if (!src.read_exact(static_cast<uint64_t>(cd_offset) + cd_pos + 46ull,
                                reinterpret_cast<uint8_t*>(entry_path.data()), name_len)) {
                return TV_REC_ERR_IO;
            }
            cd_pos += entry_hdr_total;
            ++seen_entries;

            // 1. Path traversal & symlink guards (applied to EVERY entry, including dirs)
            if (!is_safe_zip_entry_path(entry_path)) {
                return TV_REC_ERR_CORRUPT_DATA;
            }
            const uint32_t unix_file_type = (ext_attr >> 16) & 0xF000u;
            if (unix_file_type == 0xA000u) {
                return TV_REC_ERR_CORRUPT_DATA; // Symlink prohibited
            }

            // Skip harmless directory markers
            if (entry_path.back() == '/' && comp_size == 0u && uncomp_size == 0u) {
                continue;
            }

            // 2. Reject encrypted entries
            if ((gp_flags & 0x0001u) != 0u) {
                return TV_REC_ERR_CORRUPT_DATA;
            }

            // 3. Zip bomb & ADR-003 §2.4 <= 32 MiB combined per-entry in-memory buffer budget
            if (uncomp_size > TV_REC_ZIP_MAX_ENTRY_BYTES ||
                comp_size > TV_REC_ZIP_MAX_ENTRY_BYTES) {
                return TV_REC_ERR_CORRUPT_DATA;
            }
            const uint64_t combined_entry_mem =
                (method == 0u)
                    ? static_cast<uint64_t>(comp_size)
                    : (static_cast<uint64_t>(comp_size) + static_cast<uint64_t>(uncomp_size));
            if (combined_entry_mem > static_cast<uint64_t>(TV_REC_PARSER_MAX_FILE_BYTES)) {
                return TV_REC_ERR_CORRUPT_DATA;
            }
            if (uncomp_size > 0u) {
                if (comp_size == 0u ||
                    static_cast<uint64_t>(uncomp_size) >
                        static_cast<uint64_t>(comp_size) *
                            static_cast<uint64_t>(TV_REC_ZIP_MAX_COMPRESSION_RATIO)) {
                    return TV_REC_ERR_CORRUPT_DATA;
                }
            }
            if (static_cast<uint64_t>(uncomp_size) >
                TV_REC_ZIP_MAX_TOTAL_BYTES - running_total_uncompressed) {
                return TV_REC_ERR_CORRUPT_DATA;
            }

            // 4. Read Local File Header via streaming source
            uint8_t lfh[30];
            if (!src.read_exact(lfh_offset, lfh, sizeof(lfh))) {
                return TV_REC_ERR_CORRUPT_DATA;
            }
            if (read_u32_le(lfh) != 0x04034B50u) {
                return TV_REC_ERR_CORRUPT_DATA;
            }
            if ((read_u16_le(lfh + 6u) & 0x0001u) != 0u) {
                return TV_REC_ERR_CORRUPT_DATA; // Encrypted LFH prohibited
            }
            const uint16_t lfh_name_len = read_u16_le(lfh + 26u);
            const uint16_t lfh_extra_len = read_u16_le(lfh + 28u);
            const uint64_t payload_offset =
                static_cast<uint64_t>(lfh_offset) + 30ull +
                static_cast<uint64_t>(lfh_name_len) + static_cast<uint64_t>(lfh_extra_len);

            if (payload_offset > src.total_size ||
                static_cast<uint64_t>(comp_size) > src.total_size - payload_offset) {
                return TV_REC_ERR_CORRUPT_DATA;
            }

            std::vector<uint8_t> compressed(comp_size);
            if (!src.read_exact(payload_offset, compressed.data(), comp_size)) {
                return TV_REC_ERR_IO;
            }

            std::vector<uint8_t> entry_bytes;
            const uint64_t per_entry_mem_cap =
                (method == 0u)
                    ? static_cast<uint64_t>(TV_REC_PARSER_MAX_FILE_BYTES)
                    : (static_cast<uint64_t>(TV_REC_PARSER_MAX_FILE_BYTES) -
                       static_cast<uint64_t>(comp_size));
            const size_t remaining_budget = static_cast<size_t>(std::min<uint64_t>(
                std::min<uint64_t>(TV_REC_ZIP_MAX_ENTRY_BYTES, per_entry_mem_cap),
                TV_REC_ZIP_MAX_TOTAL_BYTES - running_total_uncompressed));

            if (method == 0u) {
                if (comp_size != uncomp_size || comp_size > remaining_budget) {
                    return TV_REC_ERR_CORRUPT_DATA;
                }
                entry_bytes = std::move(compressed);
            } else if (method == 8u) {
                const tv_rec_status_t inf_st = inflate_raw_deflate(
                    compressed.data(),
                    compressed.size(),
                    remaining_budget,
                    TV_REC_ZIP_MAX_COMPRESSION_RATIO,
                    entry_bytes);
                if (inf_st != TV_REC_OK) {
                    return inf_st;
                }
                if (entry_bytes.size() != static_cast<size_t>(uncomp_size)) {
                    return TV_REC_ERR_CORRUPT_DATA;
                }
            } else {
                return TV_REC_ERR_CORRUPT_DATA;
            }

            if (crc32_ieee(entry_bytes.data(), entry_bytes.size()) != expected_crc) {
                return TV_REC_ERR_CORRUPT_DATA;
            }

            running_total_uncompressed += static_cast<uint64_t>(entry_bytes.size());
            if (running_total_uncompressed > TV_REC_ZIP_MAX_TOTAL_BYTES) {
                return TV_REC_ERR_CORRUPT_DATA;
            }

            tv_rec_zip_entry_info_t info{};
            info.path = entry_path.c_str();
            info.uncompressed_size = entry_bytes.size();
            info.compressed_size = comp_size;
            info.compression_method = method;

            const tv_rec_status_t cb_st =
                on_entry(&info, entry_bytes.data(), entry_bytes.size(), user_ctx);
            if (cb_st != TV_REC_OK) {
                return cb_st;
            }
        }

        if (seen_entries != total_entries) {
            return TV_REC_ERR_CORRUPT_DATA;
        }
        return TV_REC_OK;
    } catch (const std::bad_alloc&) {
        return TV_REC_ERR_OUT_OF_MEMORY;
    } catch (...) {
        return TV_REC_ERR_CORRUPT_DATA;
    }
}

} // namespace

} // namespace traverse::rec::detail

extern "C" {

TV_REC_API tv_rec_status_t tv_rec_parse_fit_bytes(
    const uint8_t* data,
    size_t len,
    tv_rec_parsed_track_t* out_track
) {
    const tv_rec_status_t st = traverse::rec::detail::parse_fit_impl(data, len, out_track);
    if (st == TV_REC_OK && out_track != nullptr) {
        TV_REC_LOG_EMIT(
            TV_REC_LOG_CH_PARSER,
            TV_REC_LOG_INFO,
            TV_REC_EV_PARSER_TRACK,
            static_cast<int32_t>(st),
            traverse::rec::detail::kv_enum(TV_REC_KEY_IMPORT_FMT, static_cast<uint32_t>(TV_REC_FMT_FIT)),
            traverse::rec::detail::kv_u64(TV_REC_KEY_POINT_COUNT, out_track->point_count),
            traverse::rec::detail::kv_u64(TV_REC_KEY_BYTE_LEN, len));
    } else {
        TV_REC_LOG_EMIT(
            TV_REC_LOG_CH_PARSER,
            TV_REC_LOG_WARN,
            TV_REC_EV_PARSER_REJECT,
            static_cast<int32_t>(st),
            traverse::rec::detail::kv_enum(TV_REC_KEY_IMPORT_FMT, static_cast<uint32_t>(TV_REC_FMT_FIT)),
            traverse::rec::detail::kv_u64(TV_REC_KEY_BYTE_LEN, len));
    }
    return st;
}

TV_REC_API tv_rec_status_t tv_rec_parse_fit_fd(int fd, tv_rec_parsed_track_t* out_track) {
    if (out_track == nullptr) {
        return TV_REC_ERR_INVALID_ARG;
    }
    std::memset(out_track, 0, sizeof(*out_track));
    std::vector<uint8_t> raw;
    const tv_rec_status_t st =
        traverse::rec::detail::read_all_pread(fd, TV_REC_PARSER_MAX_FILE_BYTES, raw);
    if (st != TV_REC_OK) {
        TV_REC_LOG_EMIT(
            TV_REC_LOG_CH_PARSER,
            TV_REC_LOG_WARN,
            TV_REC_EV_PARSER_REJECT,
            static_cast<int32_t>(st),
            traverse::rec::detail::kv_enum(TV_REC_KEY_IMPORT_FMT, static_cast<uint32_t>(TV_REC_FMT_FIT)));
        return st;
    }
    return tv_rec_parse_fit_bytes(raw.data(), raw.size(), out_track);
}

TV_REC_API tv_rec_status_t tv_rec_parse_gpx_bytes(
    const uint8_t* data,
    size_t len,
    tv_rec_parsed_track_t* out_track
) {
    const tv_rec_status_t st = traverse::rec::detail::parse_gpx_impl(data, len, out_track);
    if (st == TV_REC_OK && out_track != nullptr) {
        TV_REC_LOG_EMIT(
            TV_REC_LOG_CH_PARSER,
            TV_REC_LOG_INFO,
            TV_REC_EV_PARSER_TRACK,
            static_cast<int32_t>(st),
            traverse::rec::detail::kv_enum(TV_REC_KEY_IMPORT_FMT, static_cast<uint32_t>(TV_REC_FMT_GPX)),
            traverse::rec::detail::kv_u64(TV_REC_KEY_POINT_COUNT, out_track->point_count),
            traverse::rec::detail::kv_u64(TV_REC_KEY_BYTE_LEN, len));
    } else {
        TV_REC_LOG_EMIT(
            TV_REC_LOG_CH_PARSER,
            TV_REC_LOG_WARN,
            TV_REC_EV_PARSER_REJECT,
            static_cast<int32_t>(st),
            traverse::rec::detail::kv_enum(TV_REC_KEY_IMPORT_FMT, static_cast<uint32_t>(TV_REC_FMT_GPX)),
            traverse::rec::detail::kv_u64(TV_REC_KEY_BYTE_LEN, len));
    }
    return st;
}

TV_REC_API tv_rec_status_t tv_rec_parse_gpx_fd(int fd, tv_rec_parsed_track_t* out_track) {
    if (out_track == nullptr) {
        return TV_REC_ERR_INVALID_ARG;
    }
    std::memset(out_track, 0, sizeof(*out_track));
    std::vector<uint8_t> raw;
    const tv_rec_status_t st =
        traverse::rec::detail::read_all_pread(fd, TV_REC_PARSER_MAX_FILE_BYTES, raw);
    if (st != TV_REC_OK) {
        TV_REC_LOG_EMIT(
            TV_REC_LOG_CH_PARSER,
            TV_REC_LOG_WARN,
            TV_REC_EV_PARSER_REJECT,
            static_cast<int32_t>(st),
            traverse::rec::detail::kv_enum(TV_REC_KEY_IMPORT_FMT, static_cast<uint32_t>(TV_REC_FMT_GPX)));
        return st;
    }
    return tv_rec_parse_gpx_bytes(raw.data(), raw.size(), out_track);
}

TV_REC_API tv_rec_status_t tv_rec_parse_tcx_bytes(
    const uint8_t* data,
    size_t len,
    tv_rec_parsed_track_t* out_track
) {
    const tv_rec_status_t st = traverse::rec::detail::parse_tcx_impl(data, len, out_track);
    if (st == TV_REC_OK && out_track != nullptr) {
        TV_REC_LOG_EMIT(
            TV_REC_LOG_CH_PARSER,
            TV_REC_LOG_INFO,
            TV_REC_EV_PARSER_TRACK,
            static_cast<int32_t>(st),
            traverse::rec::detail::kv_enum(TV_REC_KEY_IMPORT_FMT, static_cast<uint32_t>(TV_REC_FMT_TCX)),
            traverse::rec::detail::kv_u64(TV_REC_KEY_POINT_COUNT, out_track->point_count),
            traverse::rec::detail::kv_u64(TV_REC_KEY_BYTE_LEN, len));
    } else {
        TV_REC_LOG_EMIT(
            TV_REC_LOG_CH_PARSER,
            TV_REC_LOG_WARN,
            TV_REC_EV_PARSER_REJECT,
            static_cast<int32_t>(st),
            traverse::rec::detail::kv_enum(TV_REC_KEY_IMPORT_FMT, static_cast<uint32_t>(TV_REC_FMT_TCX)),
            traverse::rec::detail::kv_u64(TV_REC_KEY_BYTE_LEN, len));
    }
    return st;
}

TV_REC_API tv_rec_status_t tv_rec_parse_tcx_fd(int fd, tv_rec_parsed_track_t* out_track) {
    if (out_track == nullptr) {
        return TV_REC_ERR_INVALID_ARG;
    }
    std::memset(out_track, 0, sizeof(*out_track));
    std::vector<uint8_t> raw;
    const tv_rec_status_t st =
        traverse::rec::detail::read_all_pread(fd, TV_REC_PARSER_MAX_FILE_BYTES, raw);
    if (st != TV_REC_OK) {
        TV_REC_LOG_EMIT(
            TV_REC_LOG_CH_PARSER,
            TV_REC_LOG_WARN,
            TV_REC_EV_PARSER_REJECT,
            static_cast<int32_t>(st),
            traverse::rec::detail::kv_enum(TV_REC_KEY_IMPORT_FMT, static_cast<uint32_t>(TV_REC_FMT_TCX)));
        return st;
    }
    return tv_rec_parse_tcx_bytes(raw.data(), raw.size(), out_track);
}

TV_REC_API tv_rec_status_t tv_rec_stream_zip_bytes(
    const uint8_t* data,
    size_t len,
    tv_rec_zip_entry_fn on_entry,
    void* user_ctx
) {
    if (data == nullptr || on_entry == nullptr) {
        return TV_REC_ERR_INVALID_ARG;
    }
    traverse::rec::detail::ZipSource src{};
    src.mem = data;
    src.total_size = len;
    const tv_rec_status_t st = traverse::rec::detail::stream_zip_impl(src, on_entry, user_ctx);
    if (st != TV_REC_OK) {
        TV_REC_LOG_EMIT(
            TV_REC_LOG_CH_PARSER,
            TV_REC_LOG_WARN,
            TV_REC_EV_ZIP_REJECT,
            static_cast<int32_t>(st),
            traverse::rec::detail::kv_u64(TV_REC_KEY_BYTE_LEN, len));
    }
    return st;
}

TV_REC_API tv_rec_status_t tv_rec_stream_zip_fd(
    int fd,
    tv_rec_zip_entry_fn on_entry,
    void* user_ctx
) {
    if (fd < 0 || on_entry == nullptr) {
        return TV_REC_ERR_INVALID_ARG;
    }
    struct stat st{};
    if (::fstat(fd, &st) != 0) {
        return TV_REC_ERR_IO;
    }
    if (!S_ISREG(st.st_mode) || st.st_size < 0) {
        return TV_REC_ERR_INVALID_ARG;
    }
    traverse::rec::detail::ZipSource src{};
    src.fd = fd;
    src.total_size = static_cast<uint64_t>(st.st_size);
    const tv_rec_status_t rc = traverse::rec::detail::stream_zip_impl(src, on_entry, user_ctx);
    if (rc != TV_REC_OK) {
        TV_REC_LOG_EMIT(
            TV_REC_LOG_CH_PARSER,
            TV_REC_LOG_WARN,
            TV_REC_EV_ZIP_REJECT,
            static_cast<int32_t>(rc),
            traverse::rec::detail::kv_u64(TV_REC_KEY_BYTE_LEN, src.total_size));
    }
    return rc;
}

TV_REC_API void tv_rec_parsed_track_free(tv_rec_parsed_track_t* track) {
    if (track == nullptr) {
        return;
    }
    if (track->points != nullptr) {
        std::free(track->points);
    }
    std::memset(track, 0, sizeof(*track));
}

} // extern "C"
