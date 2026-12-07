#include "rec_internal.h"
#include "tv_rec_core.h"

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <unistd.h>

namespace {

std::atomic<int> g_sink_calls{0};
std::atomic<int> g_arg_evals{0};

void counting_sink(const tv_rec_log_record_t* record, void*) {
    if (record != nullptr) {
        g_sink_calls.fetch_add(1, std::memory_order_relaxed);
    }
}

uint64_t side_effect_arg() noexcept {
    g_arg_evals.fetch_add(1, std::memory_order_relaxed);
    return 12345ull;
}

#define REQUIRE(cond, msg)                                                                  \
    do {                                                                                    \
        if (!(cond)) {                                                                      \
            std::fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg));          \
            return EXIT_FAILURE;                                                            \
        }                                                                                   \
    } while (0)

} // namespace

int main() {
    // 1. Before any sink is registered, macro MUST NOT evaluate arguments.
    tv_rec_log_set_channel_level(TV_REC_LOG_CH_WAL, TV_REC_LOG_TRACE);
    TV_REC_LOG_EMIT(
        TV_REC_LOG_CH_WAL,
        TV_REC_LOG_ERROR,
        TV_REC_EV_WAL_APPEND_ERR,
        static_cast<int32_t>(TV_REC_ERR_IO),
        traverse::rec::detail::kv_u64(TV_REC_KEY_BYTE_LEN, side_effect_arg()));
    REQUIRE(g_arg_evals.load() == 0, "arguments must not evaluate when no sink is registered");

    // 2. Register sink, set level = WARN, emit INFO -> arguments MUST NOT evaluate (Hypothesis 2).
    REQUIRE(tv_rec_log_register_sink(&counting_sink, nullptr) == TV_REC_OK, "register sink");
    tv_rec_log_set_channel_level(TV_REC_LOG_CH_WAL, TV_REC_LOG_WARN);
    TV_REC_LOG_EMIT(
        TV_REC_LOG_CH_WAL,
        TV_REC_LOG_INFO,
        TV_REC_EV_WAL_OPEN,
        static_cast<int32_t>(TV_REC_OK),
        traverse::rec::detail::kv_u64(TV_REC_KEY_BYTE_LEN, side_effect_arg()));
    REQUIRE(g_arg_evals.load() == 0, "arguments must not evaluate when level < min_level");
    REQUIRE(g_sink_calls.load() == 0, "sink must not be invoked when level < min_level");

    // 3. Emit WARN -> evaluates once and invokes sink once.
    TV_REC_LOG_EMIT(
        TV_REC_LOG_CH_WAL,
        TV_REC_LOG_WARN,
        TV_REC_EV_WAL_FSYNC_SLOW,
        static_cast<int32_t>(TV_REC_OK),
        traverse::rec::detail::kv_u64(TV_REC_KEY_FSYNC_US, side_effect_arg()));
    REQUIRE(g_arg_evals.load() == 1, "argument must evaluate once when level >= min_level");
    REQUIRE(g_sink_calls.load() == 1, "sink must be invoked once");

    // 4. Mark handle created -> registration after handle creation is rejected.
    traverse::rec::detail::log_mark_handle_created();
    REQUIRE(tv_rec_log_register_sink(&counting_sink, nullptr) == TV_REC_ERR_INVALID_ARG,
            "register after handle creation must fail");

    std::printf("test_rec_log_macro: PASS (lazy eval verified)\n");
    return EXIT_SUCCESS;
}
