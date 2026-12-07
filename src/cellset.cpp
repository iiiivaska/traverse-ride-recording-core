#include "rec_internal.h"
#include "tv_rec_core.h"

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <new>
#include <vector>

namespace traverse::rec::detail {

namespace {

void encode_uleb128(uint64_t value, std::vector<uint8_t>& out) {
    do {
        uint8_t byte = static_cast<uint8_t>(value & 0x7Full);
        value >>= 7;
        if (value != 0ull) {
            byte |= 0x80u;
        }
        out.push_back(byte);
    } while (value != 0ull);
}

bool decode_uleb128(const uint8_t* data, size_t len, size_t& pos, uint64_t& out) noexcept {
    uint64_t result = 0ull;
    unsigned shift = 0u;
    for (int i = 0; i < 10; ++i) {
        if (pos >= len) {
            return false;
        }
        const uint8_t byte = data[pos++];
        if (i == 9 && (byte & 0xFEu) != 0u) {
            return false; // Overflow beyond 64 bits
        }
        result |= static_cast<uint64_t>(byte & 0x7Fu) << shift;
        if ((byte & 0x80u) == 0u) {
            out = result;
            return true;
        }
        shift += 7u;
    }
    return false;
}

} // namespace

} // namespace traverse::rec::detail

extern "C" {

TV_REC_API tv_rec_status_t tv_rec_cellset_encode(
    const uint64_t* cell_ids,
    size_t count,
    tv_rec_buffer_t* out_encoded
) {
    if (out_encoded == nullptr) {
        return TV_REC_ERR_INVALID_ARG;
    }
    out_encoded->data = nullptr;
    out_encoded->len = 0u;

    if (count > 0u && cell_ids == nullptr) {
        return TV_REC_ERR_INVALID_ARG;
    }

    try {
        std::vector<uint64_t> sorted;
        sorted.reserve(count);
        if (count > 0u) {
            sorted.assign(cell_ids, cell_ids + count);
            std::sort(sorted.begin(), sorted.end());
            sorted.erase(std::unique(sorted.begin(), sorted.end()), sorted.end());
        }

        std::vector<uint8_t> encoded;
        encoded.reserve(3u + sorted.size() * 4u);
        encoded.push_back(static_cast<uint8_t>(TV_REC_CELLSET_FORMAT_VERSION_V1));
        encoded.push_back(static_cast<uint8_t>(TV_REC_H3_PIN_MAJOR));
        traverse::rec::detail::encode_uleb128(static_cast<uint64_t>(sorted.size()), encoded);

        uint64_t prev = 0ull;
        for (size_t i = 0; i < sorted.size(); ++i) {
            const uint64_t val = (i == 0u) ? sorted[0] : (sorted[i] - prev);
            traverse::rec::detail::encode_uleb128(val, encoded);
            prev = sorted[i];
        }

        const tv_rec_status_t alloc_st = tv_rec_buffer_alloc(encoded.size(), out_encoded);
        if (alloc_st != TV_REC_OK) {
            return alloc_st;
        }
        std::memcpy(out_encoded->data, encoded.data(), encoded.size());
        TV_REC_LOG_EMIT(
            TV_REC_LOG_CH_H3,
            TV_REC_LOG_DEBUG,
            TV_REC_EV_H3_ENCODE,
            static_cast<int32_t>(TV_REC_OK),
            traverse::rec::detail::kv_u64(TV_REC_KEY_CELL_COUNT, sorted.size()),
            traverse::rec::detail::kv_u64(TV_REC_KEY_BYTE_LEN, encoded.size()),
            traverse::rec::detail::kv_u64(
                TV_REC_KEY_SAMPLE_CELL,
                sorted.empty() ? 0ull : sorted[0],
                TV_REC_SENS_GEO));
        return TV_REC_OK;
    } catch (const std::bad_alloc&) {
        return TV_REC_ERR_OUT_OF_MEMORY;
    } catch (...) {
        return TV_REC_ERR_CORRUPT_DATA;
    }
}

TV_REC_API tv_rec_status_t tv_rec_cellset_decode(
    const uint8_t* data,
    size_t len,
    uint8_t* out_h3_major,
    uint64_t** out_cell_ids,
    size_t* out_count
) {
    if (out_cell_ids == nullptr || out_count == nullptr) {
        return TV_REC_ERR_INVALID_ARG;
    }
    *out_cell_ids = nullptr;
    *out_count = 0u;
    if (out_h3_major != nullptr) {
        *out_h3_major = 0u;
    }
    if (data == nullptr || len < 3u) {
        return TV_REC_ERR_CORRUPT_DATA;
    }

    const uint8_t format_ver = data[0];
    if (format_ver != static_cast<uint8_t>(TV_REC_CELLSET_FORMAT_VERSION_V1)) {
        TV_REC_LOG_EMIT(
            TV_REC_LOG_CH_H3,
            TV_REC_LOG_WARN,
            TV_REC_EV_H3_DECODE_ERR,
            static_cast<int32_t>(TV_REC_ERR_UNSUPPORTED_VERSION),
            traverse::rec::detail::kv_u64(TV_REC_KEY_FORMAT_VER, format_ver));
        return TV_REC_ERR_UNSUPPORTED_VERSION;
    }
    const uint8_t h3_major = data[1];

    size_t pos = 2u;
    uint64_t count_u64 = 0ull;
    if (!traverse::rec::detail::decode_uleb128(data, len, pos, count_u64)) {
        return TV_REC_ERR_CORRUPT_DATA;
    }

    // Each cell consumes at least 1 byte in the payload -> guards against OOM DoS
    if (count_u64 > static_cast<uint64_t>(len - pos)) {
        return TV_REC_ERR_CORRUPT_DATA;
    }

    const auto count = static_cast<size_t>(count_u64);
    if (count == 0u) {
        if (pos != len) {
            return TV_REC_ERR_CORRUPT_DATA;
        }
        if (out_h3_major != nullptr) {
            *out_h3_major = h3_major;
        }
        return TV_REC_OK;
    }

    auto* arr = static_cast<uint64_t*>(std::calloc(count, sizeof(uint64_t)));
    if (arr == nullptr) {
        return TV_REC_ERR_OUT_OF_MEMORY;
    }

    uint64_t acc = 0ull;
    for (size_t i = 0; i < count; ++i) {
        uint64_t delta = 0ull;
        if (!traverse::rec::detail::decode_uleb128(data, len, pos, delta)) {
            std::free(arr);
            return TV_REC_ERR_CORRUPT_DATA;
        }
        if (i == 0u) {
            acc = delta;
        } else {
            if (delta == 0ull || delta > std::numeric_limits<uint64_t>::max() - acc) {
                std::free(arr);
                return TV_REC_ERR_CORRUPT_DATA;
            }
            acc += delta;
        }
        arr[i] = acc;
    }

    if (pos != len) {
        std::free(arr);
        return TV_REC_ERR_CORRUPT_DATA;
    }

    if (out_h3_major != nullptr) {
        *out_h3_major = h3_major;
    }
    *out_cell_ids = arr;
    *out_count = count;
    TV_REC_LOG_EMIT(
        TV_REC_LOG_CH_H3,
        TV_REC_LOG_DEBUG,
        TV_REC_EV_H3_DECODE,
        static_cast<int32_t>(TV_REC_OK),
        traverse::rec::detail::kv_u64(TV_REC_KEY_CELL_COUNT, count),
        traverse::rec::detail::kv_u64(TV_REC_KEY_H3_MAJOR, h3_major));
    return TV_REC_OK;
}

TV_REC_API void tv_rec_cellset_free(uint64_t* cell_ids) {
    if (cell_ids != nullptr) {
        std::free(cell_ids);
    }
}

} // extern "C"
