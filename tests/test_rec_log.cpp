#include "tv_rec_core.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <unistd.h>
#include <vector>

static_assert(sizeof(tv_rec_log_kv_t) == 16u, "tv_rec_log_kv_t must be 16 B");
static_assert(sizeof(tv_rec_log_record_t) == 128u, "tv_rec_log_record_t must be 128 B");
static_assert(TV_REC_LOG_MAX_KV == 6u, "TV_REC_LOG_MAX_KV must be 6");

namespace {

struct Capture {
    std::mutex mu;
    std::vector<tv_rec_log_record_t> records;
};

void capture_sink(const tv_rec_log_record_t* record, void* ctx) {
    if (record == nullptr || ctx == nullptr) {
        return;
    }
    auto* cap = static_cast<Capture*>(ctx);
    std::lock_guard<std::mutex> lock(cap->mu);
    cap->records.push_back(*record);
}

void dummy_sink(const tv_rec_log_record_t*, void*) {}

#define REQUIRE(cond, msg)                                                                  \
    do {                                                                                    \
        if (!(cond)) {                                                                      \
            std::fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg));          \
            return EXIT_FAILURE;                                                            \
        }                                                                                   \
    } while (0)

} // namespace

int main() {
    REQUIRE(tv_rec_log_dict_version() == TV_REC_LOG_DICT_VERSION, "dict version mismatch");
    REQUIRE(tv_rec_log_register_sink(nullptr, nullptr) == TV_REC_ERR_INVALID_ARG,
            "null sink must be rejected");

    Capture cap;
    REQUIRE(tv_rec_log_register_sink(&capture_sink, &cap) == TV_REC_OK,
            "first sink registration must succeed");
    REQUIRE(tv_rec_log_register_sink(&dummy_sink, nullptr) == TV_REC_ERR_INVALID_ARG,
            "second sink registration must fail without mutating sink");

    for (uint16_t ch = 0u; ch < static_cast<uint16_t>(TV_REC_LOG_CH_COUNT); ++ch) {
        tv_rec_log_set_channel_level(ch, TV_REC_LOG_DEBUG);
        REQUIRE(tv_rec_log_get_channel_level(ch) == TV_REC_LOG_DEBUG, "channel level getter mismatch");
        const char* cname = tv_rec_log_channel_name(ch);
        REQUIRE(cname != nullptr && std::strncmp(cname, "sdk.rec.", 8u) == 0, "channel name prefix");
    }

    // Static decoders must never return NULL even for unknown IDs.
    REQUIRE(tv_rec_log_channel_name(9999u) != nullptr, "unknown channel name non-null");
    REQUIRE(tv_rec_log_event_name(9999u) != nullptr, "unknown event name non-null");
    REQUIRE(tv_rec_log_key_name(9999u) != nullptr, "unknown key name non-null");
    REQUIRE(std::strcmp(tv_rec_log_event_name(TV_REC_EV_WAL_OPEN), "WAL_OPEN") == 0, "WAL_OPEN name");
    REQUIRE(std::strcmp(tv_rec_log_key_name(TV_REC_KEY_PATH_HASH), "path_hash") == 0, "path_hash name");

    // Emit real events across WAL, parser, cellset, and circle clip.
    std::string wal_path = "/tmp/tv_rec_log_test_" + std::to_string(::getpid()) + ".wal";
    ::unlink(wal_path.c_str());
    tv_rec_wal_t* wal = nullptr;
    REQUIRE(tv_rec_wal_open(wal_path.c_str(), &wal) == TV_REC_OK, "wal open");
    REQUIRE(tv_rec_wal_close(wal) == TV_REC_OK, "wal close");
    ::unlink(wal_path.c_str());

    const uint64_t cells[2] = {0x8a1f1d48a25ffffull, 0x8a1f1d48a26ffffull};
    tv_rec_buffer_t enc{};
    REQUIRE(tv_rec_cellset_encode(cells, 2u, &enc) == TV_REC_OK, "cellset encode");
    uint64_t* dec_cells = nullptr;
    size_t dec_count = 0u;
    uint8_t h3_major = 0u;
    REQUIRE(tv_rec_cellset_decode(enc.data, enc.len, &h3_major, &dec_cells, &dec_count) == TV_REC_OK,
            "cellset decode");
    tv_rec_cellset_free(dec_cells);
    tv_rec_buffer_free(&enc);

    const tv_rec_gps_fix_t pts[3] = {
        {1000, 52.5000, 13.3501, 35.0f, 5.0f, 6.0f, 0u, 0u},
        {2000, 52.5145, 13.3501, 35.0f, 5.0f, 6.0f, 0u, 0u},
        {3000, 52.5300, 13.3501, 35.0f, 5.0f, 6.0f, 0u, 0u},
    };
    const tv_rec_circle_t circle{52.5145, 13.3501, 500.0};
    const tv_rec_clip_config_t cfg{42ull, 50.0, 150.0};
    tv_rec_clipped_track_t clipped{};
    REQUIRE(tv_rec_clip_circles(pts, 3u, &circle, 1u, &cfg, &clipped) == TV_REC_OK, "clip circles");
    tv_rec_clipped_track_free(&clipped);

    // Trigger parser rejection warning.
    tv_rec_parsed_track_t parsed{};
    const uint8_t junk[4] = {1u, 2u, 3u, 4u};
    REQUIRE(tv_rec_parse_fit_bytes(junk, sizeof(junk), &parsed) != TV_REC_OK, "invalid FIT fails");

    bool saw_wal_open = false;
    bool saw_path_sens = false;
    bool saw_geo_sens = false;
    bool saw_parser_reject = false;
    bool saw_clip = false;

    {
        std::lock_guard<std::mutex> lock(cap.mu);
        REQUIRE(cap.records.size() >= 5u, "expected >= 5 real emitted records");
        for (const auto& r : cap.records) {
            REQUIRE(r.struct_size == 128u, "struct_size == 128");
            REQUIRE(r.abi_version == TV_REC_LOG_ABI_VERSION, "abi_version");
            REQUIRE(r.dict_version == TV_REC_LOG_DICT_VERSION, "dict_version");
            REQUIRE(r.mono_ns > 0ull, "mono_ns > 0");
            REQUIRE(r.kv_count <= TV_REC_LOG_MAX_KV, "kv_count <= 6");
            if (r.event_id == TV_REC_EV_WAL_OPEN) {
                saw_wal_open = true;
            }
            if (r.event_id == TV_REC_EV_PARSER_REJECT) {
                saw_parser_reject = true;
            }
            if (r.event_id == TV_REC_EV_CLIP_APPLIED) {
                saw_clip = true;
            }
            for (uint8_t i = 0u; i < r.kv_count; ++i) {
                if (r.kvs[i].sensitivity == TV_REC_SENS_PATH) {
                    saw_path_sens = true;
                }
                if (r.kvs[i].sensitivity == TV_REC_SENS_GEO) {
                    saw_geo_sens = true;
                }
            }
        }
    }

    REQUIRE(saw_wal_open, "missing WAL_OPEN event");
    REQUIRE(saw_path_sens, "missing PATH sensitivity KV");
    REQUIRE(saw_geo_sens, "missing GEO sensitivity KV");
    REQUIRE(saw_parser_reject, "missing PARSER_REJECT event");
    REQUIRE(saw_clip, "missing CLIP_APPLIED event");

    // Turning channel OFF suppresses subsequent events.
    tv_rec_log_set_channel_level(TV_REC_LOG_CH_H3, TV_REC_LOG_OFF);
    size_t before = 0u;
    {
        std::lock_guard<std::mutex> lock(cap.mu);
        before = cap.records.size();
    }
    REQUIRE(tv_rec_cellset_encode(cells, 2u, &enc) == TV_REC_OK, "cellset encode while OFF");
    tv_rec_buffer_free(&enc);
    {
        std::lock_guard<std::mutex> lock(cap.mu);
        REQUIRE(cap.records.size() == before, "OFF channel must emit 0 records");
    }

    std::printf("test_rec_log: PASS (records=%zu)\n", before);
    return EXIT_SUCCESS;
}
