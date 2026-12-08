#include "rec_internal.h"
#include "tv_rec_core.h"

#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <new>
#include <sys/stat.h>
#include <unistd.h>

namespace traverse::rec::detail {

// Deliberately non-static internal C++ symbol used to verify symbol hygiene:
// compiled with -fvisibility=hidden and excluded by linker export scripts so it
// MUST NEVER appear in exported dynamic symbol tables.
uint32_t internal_wal_magic_header() noexcept {
    return 0x54565231u; // "TVR1"
}

bool validate_buffer_capacity(size_t len) noexcept {
    constexpr size_t kMaxSingleAllocBytes = static_cast<size_t>(64u) * 1024u * 1024u;
    return len > 0u && len <= kMaxSingleAllocBytes && internal_wal_magic_header() != 0u;
}

uint32_t crc32_ieee(const uint8_t* data, size_t len) noexcept {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint32_t>(data[i]);
        for (int b = 0; b < 8; ++b) {
            const uint32_t mask = static_cast<uint32_t>(-(static_cast<int32_t>(crc & 1u)));
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

tv_rec_status_t read_all_pread(int fd, size_t max_bytes, std::vector<uint8_t>& out) noexcept {
    out.clear();
    if (fd < 0 || max_bytes == 0u) {
        return TV_REC_ERR_INVALID_ARG;
    }

    struct stat st{};
    if (::fstat(fd, &st) != 0) {
        return TV_REC_ERR_IO;
    }
    if (!S_ISREG(st.st_mode)) {
        return TV_REC_ERR_INVALID_ARG;
    }
    if (st.st_size < 0) {
        return TV_REC_ERR_IO;
    }

    const auto declared_size = static_cast<uint64_t>(st.st_size);
    if (declared_size > static_cast<uint64_t>(max_bytes)) {
        return TV_REC_ERR_CORRUPT_DATA;
    }

    try {
        out.reserve(static_cast<size_t>(declared_size));
        uint8_t chunk[16384];
        off_t offset = 0;
        for (;;) {
            const ssize_t n = ::pread(fd, chunk, sizeof(chunk), offset);
            if (n < 0) {
                if (errno == EINTR) {
                    continue;
                }
                out.clear();
                return TV_REC_ERR_IO;
            }
            if (n == 0) {
                break;
            }
            const auto count = static_cast<size_t>(n);
            if (out.size() + count > max_bytes) {
                out.clear();
                return TV_REC_ERR_CORRUPT_DATA;
            }
            out.insert(out.end(), chunk, chunk + count);
            offset += static_cast<off_t>(count);
        }
    } catch (const std::bad_alloc&) {
        out.clear();
        return TV_REC_ERR_OUT_OF_MEMORY;
    } catch (...) {
        out.clear();
        return TV_REC_ERR_IO;
    }

    return TV_REC_OK;
}

} // namespace traverse::rec::detail

extern "C" {

TV_REC_API uint32_t tv_rec_abi_version(void) {
    return TV_REC_CORE_ABI_VERSION;
}

TV_REC_API uint32_t tv_rec_h3_pin_major(void) {
    return TV_REC_H3_PIN_MAJOR;
}

TV_REC_API tv_rec_status_t tv_rec_buffer_alloc(size_t len, tv_rec_buffer_t* out_buf) {
    if (out_buf == nullptr) {
        return TV_REC_ERR_INVALID_ARG;
    }
    out_buf->data = nullptr;
    out_buf->len = 0u;

    if (!traverse::rec::detail::validate_buffer_capacity(len)) {
        return TV_REC_ERR_INVALID_ARG;
    }

    auto* raw = static_cast<uint8_t*>(std::calloc(len, sizeof(uint8_t)));
    if (raw == nullptr) {
        return TV_REC_ERR_OUT_OF_MEMORY;
    }

    out_buf->data = raw;
    out_buf->len = len;
    return TV_REC_OK;
}

TV_REC_API void tv_rec_buffer_free(tv_rec_buffer_t* buf) {
    if (buf == nullptr) {
        return;
    }
    if (buf->data != nullptr) {
        std::free(buf->data);
        buf->data = nullptr;
    }
    buf->len = 0u;
}

} // extern "C"
