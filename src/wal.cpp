#include "rec_internal.h"
#include "tv_rec_core.h"

#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <mutex>
#include <new>
#include <set>
#include <string>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>
#include <utility>
#include <vector>

struct tv_rec_wal_t {
    int fd;
    off_t write_offset;
    uint8_t format_version;
    dev_t dev;
    ino_t ino;
};

namespace traverse::rec::detail {

namespace {

using WalInodeKey = std::pair<dev_t, ino_t>;

std::mutex& active_wal_mutex() noexcept {
    static std::mutex m;
    return m;
}

std::set<WalInodeKey>& active_wal_inodes() {
    static std::set<WalInodeKey> s;
    return s;
}

bool acquire_wal_inode(dev_t dev, ino_t ino) noexcept {
    try {
        std::lock_guard<std::mutex> lock(active_wal_mutex());
        return active_wal_inodes().emplace(dev, ino).second;
    } catch (...) {
        return false;
    }
}

void release_wal_inode(dev_t dev, ino_t ino) noexcept {
    try {
        std::lock_guard<std::mutex> lock(active_wal_mutex());
        active_wal_inodes().erase(WalInodeKey{dev, ino});
    } catch (...) {
        return;
    }
}

constexpr size_t kWalHeaderBytes = 8u;
constexpr size_t kWalV1FrameBytes = 56u;
constexpr uint8_t kWalRecordTypeFix = 1u;
constexpr uint16_t kWalV1PayloadLen = 48u;
constexpr uint64_t kDefaultGapBreakMs = 30000ull;

void encode_wal_v1_header(uint8_t out[kWalHeaderBytes]) noexcept {
    out[0] = static_cast<uint8_t>(TV_REC_WAL_FORMAT_VERSION_V1);
    out[1] = static_cast<uint8_t>('T');
    out[2] = static_cast<uint8_t>('V');
    out[3] = static_cast<uint8_t>('W');
    const uint32_t crc = crc32_ieee(out, 4u);
    write_u32_le(out + 4u, crc);
}

tv_rec_status_t validate_wal_header(const uint8_t* data, size_t len, uint8_t& out_version) noexcept {
    if (len < kWalHeaderBytes) {
        return TV_REC_ERR_CORRUPT_DATA;
    }
    const uint8_t version = data[0];
    if (version == 0u || version > TV_REC_WAL_FORMAT_VERSION_V1) {
        return TV_REC_ERR_UNSUPPORTED_VERSION;
    }
    if (data[1] != static_cast<uint8_t>('T') ||
        data[2] != static_cast<uint8_t>('V') ||
        data[3] != static_cast<uint8_t>('W')) {
        return TV_REC_ERR_CORRUPT_DATA;
    }
    const uint32_t stored_crc = read_u32_le(data + 4u);
    const uint32_t calc_crc = crc32_ieee(data, 4u);
    if (stored_crc != calc_crc) {
        return TV_REC_ERR_CORRUPT_DATA;
    }
    out_version = version;
    return TV_REC_OK;
}

void encode_wal_v1_frame(const tv_rec_gps_fix_t& fix, uint8_t out[kWalV1FrameBytes]) noexcept {
    out[0] = static_cast<uint8_t>(TV_REC_WAL_FORMAT_VERSION_V1);
    out[1] = kWalRecordTypeFix;
    write_u16_le(out + 2u, kWalV1PayloadLen);
    write_u64_le(out + 4u, static_cast<uint64_t>(fix.timestamp_ms));
    write_f64_le(out + 12u, fix.lat_deg);
    write_f64_le(out + 20u, fix.lon_deg);
    write_f32_le(out + 28u, fix.altitude_m);
    write_f32_le(out + 32u, fix.horizontal_accuracy_m);
    write_f32_le(out + 36u, fix.speed_mps);
    write_u32_le(out + 40u, fix.segment_index);
    write_u32_le(out + 44u, fix.flags);
    write_u32_le(out + 48u, 0u);
    const uint32_t crc = crc32_ieee(out, 52u);
    write_u32_le(out + 52u, crc);
}

bool decode_wal_v1_frame(const uint8_t frame[kWalV1FrameBytes], tv_rec_gps_fix_t& out_fix) noexcept {
    if (frame[0] != static_cast<uint8_t>(TV_REC_WAL_FORMAT_VERSION_V1)) {
        return false;
    }
    if (frame[1] != kWalRecordTypeFix) {
        return false;
    }
    if (read_u16_le(frame + 2u) != kWalV1PayloadLen) {
        return false;
    }
    const uint32_t stored_crc = read_u32_le(frame + 52u);
    const uint32_t calc_crc = crc32_ieee(frame, 52u);
    if (stored_crc != calc_crc) {
        return false;
    }

    tv_rec_gps_fix_t fix{};
    fix.timestamp_ms = static_cast<int64_t>(read_u64_le(frame + 4u));
    fix.lat_deg = read_f64_le(frame + 12u);
    fix.lon_deg = read_f64_le(frame + 20u);
    fix.altitude_m = read_f32_le(frame + 28u);
    fix.horizontal_accuracy_m = read_f32_le(frame + 32u);
    fix.speed_mps = read_f32_le(frame + 36u);
    fix.segment_index = read_u32_le(frame + 40u);
    fix.flags = read_u32_le(frame + 44u);

    if (!is_valid_lat_lon(fix.lat_deg, fix.lon_deg)) {
        return false;
    }
    if (std::isfinite(fix.horizontal_accuracy_m) && fix.horizontal_accuracy_m < 0.0f) {
        return false;
    }

    out_fix = fix;
    return true;
}

bool pwrite_all(int fd, const uint8_t* data, size_t len, off_t offset) noexcept {
    size_t written = 0u;
    while (written < len) {
        const ssize_t n = ::pwrite(fd, data + written, len - written, offset + static_cast<off_t>(written));
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            return false;
        }
        if (n == 0) {
            return false;
        }
        written += static_cast<size_t>(n);
    }
    return true;
}

bool fsync_retry(int fd) noexcept {
    for (;;) {
        if (::fsync(fd) == 0) {
            return true;
        }
        if (errno == EINTR) {
            continue;
        }
        return false;
    }
}

bool fsync_parent_dir(const char* file_path) noexcept {
    const char* slash = std::strrchr(file_path, '/');
    std::string dir_path;
    try {
        if (slash == nullptr) {
            dir_path = ".";
        } else if (slash == file_path) {
            dir_path = "/";
        } else {
            dir_path.assign(file_path, static_cast<size_t>(slash - file_path));
        }
    } catch (...) {
        return false;
    }

    int flags = O_RDONLY;
#ifdef O_DIRECTORY
    flags |= O_DIRECTORY;
#endif
#ifdef O_CLOEXEC
    flags |= O_CLOEXEC;
#endif
    const int dir_fd = ::open(dir_path.c_str(), flags);
    if (dir_fd < 0) {
        return false;
    }
    const bool ok = fsync_retry(dir_fd);
    const int close_rc = ::close(dir_fd);
    return ok && (close_rc == 0);
}

tv_rec_status_t decode_wal_v1_stream(
    const std::vector<uint8_t>& raw,
    uint64_t gap_break_ms,
    std::vector<tv_rec_gps_fix_t>& out_fixes,
    size_t& out_valid_end_offset,
    uint8_t& out_dropped_tail,
    size_t& out_truncated_tail_bytes,
    uint32_t& out_segment_count,
    uint32_t& out_gap_break_count
) noexcept {
    out_fixes.clear();
    out_valid_end_offset = kWalHeaderBytes;
    out_dropped_tail = 0u;
    out_truncated_tail_bytes = 0u;
    out_segment_count = 0u;
    out_gap_break_count = 0u;

    const uint64_t effective_gap_ms = (gap_break_ms == 0ull) ? kDefaultGapBreakMs : gap_break_ms;

    bool has_prev = false;
    int64_t prev_ts = 0;
    uint32_t prev_raw_seg = 0u;
    uint32_t logical_seg = 0u;

    size_t offset = kWalHeaderBytes;
    try {
        while (offset < raw.size()) {
            const size_t remaining = raw.size() - offset;
            if (remaining < kWalV1FrameBytes) {
                out_dropped_tail = 1u;
                out_truncated_tail_bytes = remaining;
                break;
            }
            tv_rec_gps_fix_t fix{};
            if (!decode_wal_v1_frame(raw.data() + offset, fix)) {
                out_dropped_tail = 1u;
                out_truncated_tail_bytes = remaining;
                break;
            }

            if (has_prev) {
                const bool backward_or_gap =
                    (fix.timestamp_ms < prev_ts) ||
                    ((static_cast<uint64_t>(fix.timestamp_ms) - static_cast<uint64_t>(prev_ts)) >
                     effective_gap_ms);
                if (backward_or_gap) {
                    ++logical_seg;
                    ++out_gap_break_count;
                } else if (fix.segment_index != prev_raw_seg) {
                    ++logical_seg;
                }
            } else {
                has_prev = true;
                logical_seg = 0u;
            }

            prev_ts = fix.timestamp_ms;
            prev_raw_seg = fix.segment_index;
            fix.segment_index = logical_seg;

            out_fixes.push_back(fix);
            offset += kWalV1FrameBytes;
            out_valid_end_offset = offset;
        }
    } catch (const std::bad_alloc&) {
        out_fixes.clear();
        return TV_REC_ERR_OUT_OF_MEMORY;
    } catch (...) {
        out_fixes.clear();
        return TV_REC_ERR_CORRUPT_DATA;
    }

    if (!out_fixes.empty()) {
        out_segment_count = logical_seg + 1u;
    }
    return TV_REC_OK;
}

} // namespace

} // namespace traverse::rec::detail

extern "C" {

TV_REC_API tv_rec_status_t tv_rec_wal_open(const char* path, tv_rec_wal_t** out_wal) {
    if (path == nullptr || path[0] == '\0' || out_wal == nullptr) {
        return TV_REC_ERR_INVALID_ARG;
    }
    *out_wal = nullptr;

    int flags = O_RDWR | O_CREAT;
#ifdef O_CLOEXEC
    flags |= O_CLOEXEC;
#endif
    const int fd = ::open(path, flags, static_cast<mode_t>(0600));
    if (fd < 0) {
        return TV_REC_ERR_IO;
    }

    // INVARIANT (ADR-003 §2.3): enforce single exclusive writer per WAL file across processes and threads.
    if (::flock(fd, LOCK_EX | LOCK_NB) != 0) {
        ::close(fd);
        return TV_REC_ERR_IO;
    }

    struct stat st{};
    if (::fstat(fd, &st) != 0 || !S_ISREG(st.st_mode) || st.st_size < 0) {
        ::close(fd);
        return TV_REC_ERR_IO;
    }

    if (!traverse::rec::detail::acquire_wal_inode(st.st_dev, st.st_ino)) {
        ::close(fd);
        return TV_REC_ERR_IO;
    }

    auto fail_open = [&](tv_rec_status_t err) -> tv_rec_status_t {
        traverse::rec::detail::release_wal_inode(st.st_dev, st.st_ino);
        ::close(fd);
        return err;
    };

    off_t write_offset = 0;
    uint8_t format_version = TV_REC_WAL_FORMAT_VERSION_V1;

    if (st.st_size == 0) {
        uint8_t hdr[traverse::rec::detail::kWalHeaderBytes];
        traverse::rec::detail::encode_wal_v1_header(hdr);
        // INVARIANT (ADR-003 §2.3): fsync parent directory so newly created WAL dirent survives power loss on Linux/Android.
        if (!traverse::rec::detail::pwrite_all(fd, hdr, sizeof(hdr), 0) ||
            !traverse::rec::detail::fsync_retry(fd) ||
            !traverse::rec::detail::fsync_parent_dir(path)) {
            return fail_open(TV_REC_ERR_IO);
        }
        write_offset = static_cast<off_t>(sizeof(hdr));
    } else {
        std::vector<uint8_t> raw;
        const tv_rec_status_t read_st =
            traverse::rec::detail::read_all_pread(fd, TV_REC_PARSER_MAX_FILE_BYTES, raw);
        if (read_st != TV_REC_OK) {
            return fail_open(read_st);
        }
        const tv_rec_status_t hdr_st =
            traverse::rec::detail::validate_wal_header(raw.data(), raw.size(), format_version);
        if (hdr_st != TV_REC_OK) {
            return fail_open(hdr_st);
        }

        std::vector<tv_rec_gps_fix_t> ignored_fixes;
        size_t valid_end = 0u;
        uint8_t dropped = 0u;
        size_t trunc_bytes = 0u;
        uint32_t seg_count = 0u;
        uint32_t gap_count = 0u;
        const tv_rec_status_t dec_st = traverse::rec::detail::decode_wal_v1_stream(
            raw, 0ull, ignored_fixes, valid_end, dropped, trunc_bytes, seg_count, gap_count);
        if (dec_st != TV_REC_OK) {
            return fail_open(dec_st);
        }

        if (valid_end < raw.size()) {
            if (::ftruncate(fd, static_cast<off_t>(valid_end)) != 0 ||
                !traverse::rec::detail::fsync_retry(fd)) {
                return fail_open(TV_REC_ERR_IO);
            }
        }
        write_offset = static_cast<off_t>(valid_end);
    }

    auto* handle = static_cast<tv_rec_wal_t*>(std::calloc(1u, sizeof(tv_rec_wal_t)));
    if (handle == nullptr) {
        return fail_open(TV_REC_ERR_OUT_OF_MEMORY);
    }
    handle->fd = fd;
    handle->write_offset = write_offset;
    handle->format_version = format_version;
    handle->dev = st.st_dev;
    handle->ino = st.st_ino;
    traverse::rec::detail::log_mark_handle_created();
    TV_REC_LOG_EMIT(
        TV_REC_LOG_CH_WAL,
        TV_REC_LOG_INFO,
        TV_REC_EV_WAL_OPEN,
        static_cast<int32_t>(TV_REC_OK),
        traverse::rec::detail::kv_u64(TV_REC_KEY_FORMAT_VER, handle->format_version),
        traverse::rec::detail::kv_u64(
            TV_REC_KEY_PATH_HASH,
            traverse::rec::detail::log_hash_path(path),
            TV_REC_SENS_PATH));
    *out_wal = handle;
    return TV_REC_OK;
}

TV_REC_API tv_rec_status_t tv_rec_wal_append_fix(tv_rec_wal_t* wal, const tv_rec_gps_fix_t* fix) {
    if (wal == nullptr || wal->fd < 0 || fix == nullptr) {
        return TV_REC_ERR_INVALID_ARG;
    }
    if (!traverse::rec::detail::is_valid_lat_lon(fix->lat_deg, fix->lon_deg)) {
        return TV_REC_ERR_INVALID_ARG;
    }
    if (std::isfinite(fix->horizontal_accuracy_m) && fix->horizontal_accuracy_m < 0.0f) {
        return TV_REC_ERR_INVALID_ARG;
    }

    uint8_t frame[traverse::rec::detail::kWalV1FrameBytes];
    traverse::rec::detail::encode_wal_v1_frame(*fix, frame);

    const off_t prev_offset = wal->write_offset;
    const uint64_t t0_ns = traverse::rec::detail::log_level_enabled(TV_REC_LOG_CH_WAL, TV_REC_LOG_WARN)
        ? traverse::rec::detail::log_monotonic_boot_ns()
        : 0ull;
    if (!traverse::rec::detail::pwrite_all(wal->fd, frame, sizeof(frame), prev_offset) ||
        !traverse::rec::detail::fsync_retry(wal->fd)) {
        if (::ftruncate(wal->fd, prev_offset) != 0) {
            // Best-effort rollback on I/O failure; caller receives TV_REC_ERR_IO
        }
        (void)traverse::rec::detail::fsync_retry(wal->fd);
        TV_REC_LOG_EMIT(
            TV_REC_LOG_CH_WAL,
            TV_REC_LOG_ERROR,
            TV_REC_EV_WAL_APPEND_ERR,
            static_cast<int32_t>(TV_REC_ERR_IO),
            traverse::rec::detail::kv_u64(TV_REC_KEY_FORMAT_VER, wal->format_version));
        return TV_REC_ERR_IO;
    }

    if (t0_ns != 0ull) {
        const uint64_t fsync_us = (traverse::rec::detail::log_monotonic_boot_ns() - t0_ns) / 1000ull;
        if (fsync_us >= 5000ull) {
            TV_REC_LOG_EMIT(
                TV_REC_LOG_CH_WAL,
                TV_REC_LOG_WARN,
                TV_REC_EV_WAL_FSYNC_SLOW,
                static_cast<int32_t>(TV_REC_OK),
                traverse::rec::detail::kv_u64(TV_REC_KEY_FSYNC_US, fsync_us),
                traverse::rec::detail::kv_u64(TV_REC_KEY_FORMAT_VER, wal->format_version));
        }
    }

    wal->write_offset = prev_offset + static_cast<off_t>(sizeof(frame));
    return TV_REC_OK;
}

TV_REC_API tv_rec_status_t tv_rec_wal_recover(
    const char* path,
    uint64_t gap_break_ms,
    tv_rec_wal_recovery_t* out_recovery
) {
    if (path == nullptr || path[0] == '\0' || out_recovery == nullptr) {
        return TV_REC_ERR_INVALID_ARG;
    }
    std::memset(out_recovery, 0, sizeof(*out_recovery));

    int flags = O_RDONLY;
#ifdef O_CLOEXEC
    flags |= O_CLOEXEC;
#endif
    const int fd = ::open(path, flags);
    if (fd < 0) {
        return TV_REC_ERR_IO;
    }

    std::vector<uint8_t> raw;
    const tv_rec_status_t read_st =
        traverse::rec::detail::read_all_pread(fd, TV_REC_PARSER_MAX_FILE_BYTES, raw);
    ::close(fd);
    if (read_st != TV_REC_OK) {
        return read_st;
    }

    uint8_t version = 0u;
    const tv_rec_status_t hdr_st =
        traverse::rec::detail::validate_wal_header(raw.data(), raw.size(), version);
    if (hdr_st != TV_REC_OK) {
        return hdr_st;
    }

    std::vector<tv_rec_gps_fix_t> fixes;
    size_t valid_end = 0u;
    uint8_t dropped = 0u;
    size_t trunc_bytes = 0u;
    uint32_t seg_count = 0u;
    uint32_t gap_count = 0u;

    tv_rec_status_t dec_st = TV_REC_ERR_UNSUPPORTED_VERSION;
    if (version == TV_REC_WAL_FORMAT_VERSION_V1) {
        dec_st = traverse::rec::detail::decode_wal_v1_stream(
            raw, gap_break_ms, fixes, valid_end, dropped, trunc_bytes, seg_count, gap_count);
    }
    if (dec_st != TV_REC_OK) {
        return dec_st;
    }

    if (!fixes.empty()) {
        auto* arr = static_cast<tv_rec_gps_fix_t*>(
            std::calloc(fixes.size(), sizeof(tv_rec_gps_fix_t)));
        if (arr == nullptr) {
            return TV_REC_ERR_OUT_OF_MEMORY;
        }
        std::memcpy(arr, fixes.data(), fixes.size() * sizeof(tv_rec_gps_fix_t));
        out_recovery->fixes = arr;
        out_recovery->fix_count = fixes.size();
    }

    out_recovery->format_version = version;
    out_recovery->dropped_corrupt_tail = dropped;
    out_recovery->segment_count = seg_count;
    out_recovery->gap_break_count = gap_count;
    out_recovery->truncated_tail_bytes = trunc_bytes;
    if (dropped != 0u) {
        TV_REC_LOG_EMIT(
            TV_REC_LOG_CH_WAL,
            TV_REC_LOG_WARN,
            TV_REC_EV_WAL_CORRUPT_TAIL,
            static_cast<int32_t>(TV_REC_OK),
            traverse::rec::detail::kv_u64(TV_REC_KEY_TRUNC_BYTES, trunc_bytes),
            traverse::rec::detail::kv_u64(TV_REC_KEY_FIX_COUNT, out_recovery->fix_count),
            traverse::rec::detail::kv_u64(
                TV_REC_KEY_PATH_HASH,
                traverse::rec::detail::log_hash_path(path),
                TV_REC_SENS_PATH));
    } else {
        TV_REC_LOG_EMIT(
            TV_REC_LOG_CH_WAL,
            TV_REC_LOG_INFO,
            TV_REC_EV_WAL_RECOVER,
            static_cast<int32_t>(TV_REC_OK),
            traverse::rec::detail::kv_u64(TV_REC_KEY_FORMAT_VER, version),
            traverse::rec::detail::kv_u64(TV_REC_KEY_FIX_COUNT, out_recovery->fix_count),
            traverse::rec::detail::kv_u64(TV_REC_KEY_SEG_COUNT, seg_count),
            traverse::rec::detail::kv_u64(TV_REC_KEY_GAP_BREAKS, gap_count));
    }
    return TV_REC_OK;
}

TV_REC_API void tv_rec_wal_recovery_free(tv_rec_wal_recovery_t* recovery) {
    if (recovery == nullptr) {
        return;
    }
    if (recovery->fixes != nullptr) {
        std::free(recovery->fixes);
    }
    std::memset(recovery, 0, sizeof(*recovery));
}

TV_REC_API tv_rec_status_t tv_rec_wal_close(tv_rec_wal_t* wal) {
    if (wal == nullptr) {
        return TV_REC_OK;
    }
    tv_rec_status_t status = TV_REC_OK;
    if (wal->fd >= 0) {
        if (!traverse::rec::detail::fsync_retry(wal->fd)) {
            status = TV_REC_ERR_IO;
        }
        (void)::flock(wal->fd, LOCK_UN);
        traverse::rec::detail::release_wal_inode(wal->dev, wal->ino);
        if (::close(wal->fd) != 0) {
            status = TV_REC_ERR_IO;
        }
        wal->fd = -1;
    }
    TV_REC_LOG_EMIT(
        TV_REC_LOG_CH_WAL,
        TV_REC_LOG_INFO,
        TV_REC_EV_WAL_CLOSE,
        static_cast<int32_t>(status),
        traverse::rec::detail::kv_u64(TV_REC_KEY_FORMAT_VER, wal->format_version));
    std::free(wal);
    return status;
}

} // extern "C"
