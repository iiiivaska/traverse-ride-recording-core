#include "rec_internal.h"
#include "tv_rec_core.h"

#include <atomic>
#include <cstdint>
#include <cstring>
#include <pthread.h>
#include <type_traits>

#if defined(__APPLE__)
#include <mach/mach_time.h>
#elif defined(__linux__)
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>
#else
#include <chrono>
#endif

static_assert(sizeof(tv_rec_log_kv_t) == 16u, "tv_rec_log_kv_t must be 16 bytes");
static_assert(sizeof(tv_rec_log_record_t) == 128u, "tv_rec_log_record_t must be 128 bytes");
static_assert(std::is_standard_layout_v<tv_rec_log_record_t>, "tv_rec_log_record_t must be standard layout");
static_assert(std::is_trivially_copyable_v<tv_rec_log_record_t>, "tv_rec_log_record_t must be trivially copyable");

namespace traverse::rec::detail {

namespace {

#if defined(NDEBUG)
constexpr uint8_t kDefaultRecLogLevel = static_cast<uint8_t>(TV_REC_LOG_WARN);
#else
constexpr uint8_t kDefaultRecLogLevel = static_cast<uint8_t>(TV_REC_LOG_INFO);
#endif

std::atomic<bool> g_handle_created{false};
tv_rec_log_sink_fn g_sink_fn = nullptr;
void* g_sink_ctx = nullptr;

uint32_t current_tid_hash() noexcept {
    uint64_t raw_tid = 0u;
#if defined(__APPLE__)
    (void)::pthread_threadid_np(nullptr, &raw_tid);
#elif defined(__linux__)
    raw_tid = static_cast<uint64_t>(::syscall(SYS_gettid));
#else
    raw_tid = reinterpret_cast<uintptr_t>(::pthread_self());
#endif
    uint64_t x = raw_tid ^ 0x9e3779b97f4a7c15ull;
    x = (x ^ (x >> 30u)) * 0xbf58476d1ce4e5b9ull;
    x = (x ^ (x >> 27u)) * 0x94d049bb133111ebull;
    return static_cast<uint32_t>(x ^ (x >> 31u));
}

} // namespace

std::atomic<uint8_t> g_channel_levels[TV_REC_LOG_CH_COUNT] = {
    {kDefaultRecLogLevel},
    {kDefaultRecLogLevel},
    {kDefaultRecLogLevel},
    {kDefaultRecLogLevel},
    {kDefaultRecLogLevel},
};

// State: 0 = unregistered, 1 = registering, 2 = published (immutable process-lifetime sink).
std::atomic<uint8_t> g_sink_state{0u};

void log_mark_handle_created() noexcept {
    g_handle_created.store(true, std::memory_order_release);
}

uint64_t log_monotonic_boot_ns() noexcept {
#if defined(__APPLE__)
    static mach_timebase_info_data_t tb = []() noexcept {
        mach_timebase_info_data_t info{1u, 1u};
        (void)::mach_timebase_info(&info);
        if (info.denom == 0u) {
            info.numer = 1u;
            info.denom = 1u;
        }
        return info;
    }();
    // INVARIANT (ADR-006 §4.2): mach_continuous_time advances during sleep, matching CLOCK_BOOTTIME.
    const uint64_t ticks = ::mach_continuous_time();
    return static_cast<uint64_t>((static_cast<unsigned __int128>(ticks) * tb.numer) / tb.denom);
#elif defined(__linux__)
    struct timespec ts{};
    if (::clock_gettime(CLOCK_BOOTTIME, &ts) != 0) {
        (void)::clock_gettime(CLOCK_MONOTONIC, &ts);
    }
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ull + static_cast<uint64_t>(ts.tv_nsec);
#else
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
#endif
}

uint64_t log_hash_path(const char* path) noexcept {
    if (path == nullptr) {
        return 0ull;
    }
    uint64_t h = 14695981039346656037ull;
    for (const unsigned char* p = reinterpret_cast<const unsigned char*>(path); *p != 0u; ++p) {
        h ^= static_cast<uint64_t>(*p);
        h *= 1099511628211ull;
    }
    return h;
}

void log_emit_impl(
    uint16_t channel_id,
    tv_rec_log_level_t level,
    uint16_t event_id,
    int32_t status_code,
    std::initializer_list<tv_rec_log_kv_t> kvs
) noexcept {
    if (g_sink_state.load(std::memory_order_acquire) != 2u) {
        return;
    }
    const tv_rec_log_sink_fn sink = g_sink_fn;
    void* const ctx = g_sink_ctx;
    if (sink == nullptr) {
        return;
    }

    tv_rec_log_record_t rec{};
    rec.struct_size = static_cast<uint32_t>(sizeof(tv_rec_log_record_t));
    rec.abi_version = static_cast<uint16_t>(TV_REC_LOG_ABI_VERSION);
    rec.dict_version = static_cast<uint16_t>(TV_REC_LOG_DICT_VERSION);
    rec.channel_id = channel_id;
    rec.event_id = event_id;
    rec.level = static_cast<uint8_t>(level);
    rec.status_code = status_code;
    rec.tid_hash = current_tid_hash();
    rec.mono_ns = log_monotonic_boot_ns();

    uint8_t n = 0u;
    for (const tv_rec_log_kv_t& kv : kvs) {
        if (n >= TV_REC_LOG_MAX_KV) {
            break;
        }
        if (kv.type == static_cast<uint8_t>(TV_REC_KV_NONE)) {
            continue;
        }
        rec.kvs[n] = kv;
        rec.kvs[n].reserved = 0u;
        ++n;
    }
    rec.kv_count = n;
    sink(&rec, ctx);
}

} // namespace traverse::rec::detail

extern "C" {

TV_REC_API tv_rec_status_t tv_rec_log_register_sink(tv_rec_log_sink_fn fn, void* ctx) {
    if (fn == nullptr || traverse::rec::detail::g_handle_created.load(std::memory_order_acquire)) {
        return TV_REC_ERR_INVALID_ARG;
    }
    uint8_t expected = 0u;
    if (!traverse::rec::detail::g_sink_state.compare_exchange_strong(
            expected, 1u, std::memory_order_acq_rel, std::memory_order_acquire)) {
        return TV_REC_ERR_INVALID_ARG;
    }
    traverse::rec::detail::g_sink_fn = fn;
    traverse::rec::detail::g_sink_ctx = ctx;
    traverse::rec::detail::g_sink_state.store(2u, std::memory_order_release);
    return TV_REC_OK;
}

TV_REC_API void tv_rec_log_set_channel_level(uint16_t channel_id, tv_rec_log_level_t min_level) {
    if (channel_id >= static_cast<uint16_t>(TV_REC_LOG_CH_COUNT)) {
        return;
    }
    const uint8_t clamped =
        (static_cast<uint8_t>(min_level) > static_cast<uint8_t>(TV_REC_LOG_OFF))
            ? static_cast<uint8_t>(TV_REC_LOG_OFF)
            : static_cast<uint8_t>(min_level);
    traverse::rec::detail::g_channel_levels[channel_id].store(clamped, std::memory_order_relaxed);
}

TV_REC_API tv_rec_log_level_t tv_rec_log_get_channel_level(uint16_t channel_id) {
    if (channel_id >= static_cast<uint16_t>(TV_REC_LOG_CH_COUNT)) {
        return TV_REC_LOG_OFF;
    }
    return static_cast<tv_rec_log_level_t>(
        traverse::rec::detail::g_channel_levels[channel_id].load(std::memory_order_relaxed));
}

TV_REC_API const char* tv_rec_log_event_name(uint16_t event_id) {
    switch (event_id) {
        case TV_REC_EV_WAL_OPEN: return "WAL_OPEN";
        case TV_REC_EV_WAL_APPEND_ERR: return "WAL_APPEND_ERR";
        case TV_REC_EV_WAL_FSYNC_SLOW: return "WAL_FSYNC_SLOW";
        case TV_REC_EV_WAL_RECOVER: return "WAL_RECOVER";
        case TV_REC_EV_WAL_CORRUPT_TAIL: return "WAL_CORRUPT_TAIL";
        case TV_REC_EV_WAL_CLOSE: return "WAL_CLOSE";
        case TV_REC_EV_PARSER_TRACK: return "PARSER_TRACK";
        case TV_REC_EV_PARSER_REJECT: return "PARSER_REJECT";
        case TV_REC_EV_ZIP_ENTRY: return "ZIP_ENTRY";
        case TV_REC_EV_ZIP_REJECT: return "ZIP_REJECT";
        case TV_REC_EV_ANTICHEAT_SUMMARY: return "ANTICHEAT_SUMMARY";
        case TV_REC_EV_ANTICHEAT_ANOMALY: return "ANTICHEAT_ANOMALY";
        case TV_REC_EV_H3_ENCODE: return "H3_ENCODE";
        case TV_REC_EV_H3_DECODE: return "H3_DECODE";
        case TV_REC_EV_H3_DECODE_ERR: return "H3_DECODE_ERR";
        case TV_REC_EV_CLIP_APPLIED: return "CLIP_APPLIED";
        default: return "UNKNOWN_EVENT";
    }
}

TV_REC_API const char* tv_rec_log_channel_name(uint16_t channel_id) {
    switch (channel_id) {
        case TV_REC_LOG_CH_WAL: return "sdk.rec.wal";
        case TV_REC_LOG_CH_PARSER: return "sdk.rec.parser";
        case TV_REC_LOG_CH_ANTICHEAT: return "sdk.rec.anticheat";
        case TV_REC_LOG_CH_H3: return "sdk.rec.h3";
        case TV_REC_LOG_CH_CLIP: return "sdk.rec.clip";
        default: return "sdk.rec.unknown";
    }
}

TV_REC_API const char* tv_rec_log_key_name(uint16_t key_id) {
    switch (key_id) {
        case TV_REC_KEY_NONE: return "none";
        case TV_REC_KEY_FORMAT_VER: return "format_ver";
        case TV_REC_KEY_FSYNC_US: return "fsync_us";
        case TV_REC_KEY_FIX_COUNT: return "fix_count";
        case TV_REC_KEY_SEG_COUNT: return "seg_count";
        case TV_REC_KEY_GAP_BREAKS: return "gap_breaks";
        case TV_REC_KEY_TRUNC_BYTES: return "trunc_bytes";
        case TV_REC_KEY_POINT_COUNT: return "point_count";
        case TV_REC_KEY_IMPORT_FMT: return "import_fmt";
        case TV_REC_KEY_BYTE_LEN: return "byte_len";
        case TV_REC_KEY_MOTORIZED_CNT: return "motorized_cnt";
        case TV_REC_KEY_TELEPORT_CNT: return "teleport_cnt";
        case TV_REC_KEY_DRIFT_CNT: return "drift_cnt";
        case TV_REC_KEY_CELL_COUNT: return "cell_count";
        case TV_REC_KEY_H3_MAJOR: return "h3_major";
        case TV_REC_KEY_CIRCLE_COUNT: return "circle_count";
        case TV_REC_KEY_TRIM_M: return "trim_m";
        case TV_REC_KEY_PATH_HASH: return "path_hash";
        case TV_REC_KEY_SAMPLE_CELL: return "sample_cell";
        case TV_REC_KEY_HEART_RATE: return "heart_rate";
        default: return "unknown_key";
    }
}

TV_REC_API uint16_t tv_rec_log_dict_version(void) {
    return static_cast<uint16_t>(TV_REC_LOG_DICT_VERSION);
}

} // extern "C"
