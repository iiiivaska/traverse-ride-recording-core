#include "tv_rec_core.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <atomic>
#include <exception>
#include <fstream>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

namespace {

int g_failures = 0;

#define EXPECT_TRUE(cond)                                                                      \
    do {                                                                                       \
        if (!(cond)) {                                                                         \
            std::fprintf(stderr, "FAIL %s:%d: expected true: %s\n", __FILE__, __LINE__, #cond); \
            ++g_failures;                                                                      \
        }                                                                                      \
    } while (0)

#define EXPECT_EQ(a, b)                                                                        \
    do {                                                                                       \
        if ((a) != (b)) {                                                                      \
            std::fprintf(stderr, "FAIL %s:%d: %s != %s\n", __FILE__, __LINE__, #a, #b);        \
            ++g_failures;                                                                      \
        }                                                                                      \
    } while (0)

#define EXPECT_NEAR(a, b, eps)                                                                 \
    do {                                                                                       \
        if (std::fabs((a) - (b)) > (eps)) {                                                    \
            std::fprintf(stderr, "FAIL %s:%d: |%g - %g| > %g\n", __FILE__, __LINE__,           \
                         static_cast<double>(a), static_cast<double>(b),                       \
                         static_cast<double>(eps));                                            \
            ++g_failures;                                                                      \
        }                                                                                      \
    } while (0)

std::string make_temp_wal_path(const char* suffix) {
    char tmpl[] = "/tmp/tv_rec_wal_test_XXXXXX";
    int fd = ::mkstemp(tmpl);
    if (fd >= 0) {
        ::close(fd);
        ::unlink(tmpl);
    }
    return std::string(tmpl) + suffix;
}

tv_rec_gps_fix_t make_fix(int64_t ts_ms, double lat, double lon, float alt = 34.0f, float acc = 5.0f,
                          float spd = 6.5f) {
    tv_rec_gps_fix_t f{};
    f.timestamp_ms = ts_ms;
    f.lat_deg = lat;
    f.lon_deg = lon;
    f.altitude_m = alt;
    f.horizontal_accuracy_m = acc;
    f.speed_mps = spd;
    f.segment_index = 0;
    f.flags = 0;
    return f;
}

void test_wal_roundtrip_and_idempotent_recovery() {
    const std::string path = make_temp_wal_path(".wal");

    tv_rec_wal_t* wal = nullptr;
    EXPECT_EQ(tv_rec_wal_open(path.c_str(), &wal), TV_REC_OK);
    EXPECT_TRUE(wal != nullptr);

    const tv_rec_gps_fix_t fixes[3] = {
        make_fix(1767254400000LL, 52.51450, 13.35010, 34.0f, 4.5f, 6.2f),
        make_fix(1767254401000LL, 52.51455, 13.35020, 34.1f, 4.2f, 6.4f),
        make_fix(1767254402000LL, 52.51460, 13.35030, 34.2f, 4.0f, 6.3f),
    };
    for (const auto& f : fixes) {
        EXPECT_EQ(tv_rec_wal_append_fix(wal, &f), TV_REC_OK);
    }
    EXPECT_EQ(tv_rec_wal_close(wal), TV_REC_OK);

    // Recover twice to assert idempotency
    for (int pass = 0; pass < 2; ++pass) {
        tv_rec_wal_recovery_t rec{};
        EXPECT_EQ(tv_rec_wal_recover(path.c_str(), 30000, &rec), TV_REC_OK);
        EXPECT_EQ(rec.format_version, TV_REC_WAL_FORMAT_VERSION_V1);
        EXPECT_EQ(rec.fix_count, 3u);
        EXPECT_EQ(rec.segment_count, 1u);
        EXPECT_EQ(rec.gap_break_count, 0u);
        EXPECT_EQ(rec.dropped_corrupt_tail, 0u);
        EXPECT_EQ(rec.truncated_tail_bytes, 0u);
        if (rec.fix_count == 3u) {
            EXPECT_EQ(rec.fixes[0].timestamp_ms, fixes[0].timestamp_ms);
            EXPECT_NEAR(rec.fixes[2].lat_deg, fixes[2].lat_deg, 1e-9);
            EXPECT_NEAR(rec.fixes[2].lon_deg, fixes[2].lon_deg, 1e-9);
            EXPECT_EQ(rec.fixes[2].segment_index, 0u);
        }
        tv_rec_wal_recovery_free(&rec);
    }

    ::unlink(path.c_str());
}

void test_wal_hypothesis1_corrupt_tail_truncation() {
    const std::string path = make_temp_wal_path("_crash.wal");
    tv_rec_wal_t* wal = nullptr;
    EXPECT_EQ(tv_rec_wal_open(path.c_str(), &wal), TV_REC_OK);

    for (int i = 0; i < 5; ++i) {
        auto f = make_fix(1767254400000LL + i * 1000LL, 52.5145 + i * 0.0001, 13.3501 + i * 0.0001);
        EXPECT_EQ(tv_rec_wal_append_fix(wal, &f), TV_REC_OK);
    }
    EXPECT_EQ(tv_rec_wal_close(wal), TV_REC_OK);

    // Hypothesis 1: append 5 random garbage bytes simulating power loss mid-frame
    {
        std::ofstream ofs(path, std::ios::binary | std::ios::app);
        const char garbage[5] = {static_cast<char>(0xDE), static_cast<char>(0xAD),
                                 static_cast<char>(0xBE), static_cast<char>(0xEF),
                                 static_cast<char>(0x42)};
        ofs.write(garbage, sizeof(garbage));
    }

    tv_rec_wal_recovery_t rec{};
    EXPECT_EQ(tv_rec_wal_recover(path.c_str(), 30000, &rec), TV_REC_OK);
    EXPECT_EQ(rec.fix_count, 5u);
    EXPECT_EQ(rec.dropped_corrupt_tail, 1u);
    EXPECT_EQ(rec.truncated_tail_bytes, 5u);
    tv_rec_wal_recovery_free(&rec);

    // Reopening after crash should truncate the corrupt tail cleanly and allow new appends
    EXPECT_EQ(tv_rec_wal_open(path.c_str(), &wal), TV_REC_OK);
    auto f6 = make_fix(1767254405000LL, 52.5150, 13.3506);
    EXPECT_EQ(tv_rec_wal_append_fix(wal, &f6), TV_REC_OK);
    EXPECT_EQ(tv_rec_wal_close(wal), TV_REC_OK);

    tv_rec_wal_recovery_t rec2{};
    EXPECT_EQ(tv_rec_wal_recover(path.c_str(), 30000, &rec2), TV_REC_OK);
    EXPECT_EQ(rec2.fix_count, 6u);
    EXPECT_EQ(rec2.dropped_corrupt_tail, 0u);
    tv_rec_wal_recovery_free(&rec2);

    ::unlink(path.c_str());
}

void test_wal_oem_kill_gap_creates_new_segment() {
    const std::string path = make_temp_wal_path("_oem_gap.wal");
    tv_rec_wal_t* wal = nullptr;
    EXPECT_EQ(tv_rec_wal_open(path.c_str(), &wal), TV_REC_OK);

    auto f0 = make_fix(1767254400000LL, 52.5145, 13.3501);
    auto f1 = make_fix(1767254401000LL, 52.5146, 13.3502);
    // 2-minute OEM battery killer downtime gap (120,000 ms > 30,000 ms)
    auto f2 = make_fix(1767254521000LL, 52.5180, 13.3550);
    auto f3 = make_fix(1767254522000LL, 52.5181, 13.3551);

    EXPECT_EQ(tv_rec_wal_append_fix(wal, &f0), TV_REC_OK);
    EXPECT_EQ(tv_rec_wal_append_fix(wal, &f1), TV_REC_OK);
    EXPECT_EQ(tv_rec_wal_append_fix(wal, &f2), TV_REC_OK);
    EXPECT_EQ(tv_rec_wal_append_fix(wal, &f3), TV_REC_OK);
    EXPECT_EQ(tv_rec_wal_close(wal), TV_REC_OK);

    tv_rec_wal_recovery_t rec{};
    EXPECT_EQ(tv_rec_wal_recover(path.c_str(), 30000, &rec), TV_REC_OK);
    EXPECT_EQ(rec.fix_count, 4u);
    EXPECT_EQ(rec.segment_count, 2u);
    EXPECT_EQ(rec.gap_break_count, 1u);
    if (rec.fix_count == 4u) {
        EXPECT_EQ(rec.fixes[0].segment_index, 0u);
        EXPECT_EQ(rec.fixes[1].segment_index, 0u);
        EXPECT_EQ(rec.fixes[2].segment_index, 1u);
        EXPECT_EQ(rec.fixes[3].segment_index, 1u);
    }
    tv_rec_wal_recovery_free(&rec);

    ::unlink(path.c_str());
}

void test_wal_v1_golden_fixture(const char* golden_path) {
    tv_rec_wal_recovery_t rec{};
    EXPECT_EQ(tv_rec_wal_recover(golden_path, 30000, &rec), TV_REC_OK);
    EXPECT_EQ(rec.format_version, TV_REC_WAL_FORMAT_VERSION_V1);
    EXPECT_EQ(rec.fix_count, 4u);
    EXPECT_EQ(rec.segment_count, 2u);
    EXPECT_EQ(rec.gap_break_count, 1u);
    EXPECT_EQ(rec.dropped_corrupt_tail, 0u);
    if (rec.fix_count == 4u) {
        // Berlin Tiergarten synthetic bbox [52.500..52.530], [13.330..13.390]
        for (size_t i = 0; i < rec.fix_count; ++i) {
            EXPECT_TRUE(rec.fixes[i].lat_deg >= 52.500 && rec.fixes[i].lat_deg <= 52.530);
            EXPECT_TRUE(rec.fixes[i].lon_deg >= 13.330 && rec.fixes[i].lon_deg <= 13.390);
        }
        EXPECT_NEAR(rec.fixes[0].lat_deg, 52.51450, 1e-6);
        EXPECT_NEAR(rec.fixes[0].lon_deg, 13.35010, 1e-6);
        EXPECT_EQ(rec.fixes[0].segment_index, 0u);
        EXPECT_EQ(rec.fixes[2].segment_index, 1u);
    }
    tv_rec_wal_recovery_free(&rec);
}

void test_wal_unsupported_version_rejected() {
    const std::string path = make_temp_wal_path("_v99.wal");
    {
        std::ofstream ofs(path, std::ios::binary);
        const uint8_t future_hdr[8] = {99u, 'T', 'V', 'W', 0, 0, 0, 0};
        ofs.write(reinterpret_cast<const char*>(future_hdr), sizeof(future_hdr));
    }
    tv_rec_wal_recovery_t rec{};
    EXPECT_EQ(tv_rec_wal_recover(path.c_str(), 30000, &rec), TV_REC_ERR_UNSUPPORTED_VERSION);
    tv_rec_wal_recovery_free(&rec);
    ::unlink(path.c_str());
}

void test_wal_rejects_second_concurrent_writer() {
    const std::string path = make_temp_wal_path("_exclusive.wal");
    tv_rec_wal_t* wal1 = nullptr;
    tv_rec_wal_t* wal2 = nullptr;
    EXPECT_EQ(tv_rec_wal_open(path.c_str(), &wal1), TV_REC_OK);
    EXPECT_TRUE(wal1 != nullptr);

    EXPECT_EQ(tv_rec_wal_open(path.c_str(), &wal2), TV_REC_ERR_IO);
    EXPECT_TRUE(wal2 == nullptr);

    auto f1 = make_fix(1767254400000LL, 52.5145, 13.3501);
    EXPECT_EQ(tv_rec_wal_append_fix(wal1, &f1), TV_REC_OK);
    EXPECT_EQ(tv_rec_wal_close(wal1), TV_REC_OK);

    // After closing first writer, reopening succeeds and preserves confirmed fix
    EXPECT_EQ(tv_rec_wal_open(path.c_str(), &wal2), TV_REC_OK);
    auto f2 = make_fix(1767254401000LL, 52.5146, 13.3502);
    EXPECT_EQ(tv_rec_wal_append_fix(wal2, &f2), TV_REC_OK);
    EXPECT_EQ(tv_rec_wal_close(wal2), TV_REC_OK);

    tv_rec_wal_recovery_t rec{};
    EXPECT_EQ(tv_rec_wal_recover(path.c_str(), 30000, &rec), TV_REC_OK);
    EXPECT_EQ(rec.fix_count, 2u);
    tv_rec_wal_recovery_free(&rec);
    ::unlink(path.c_str());
}

void test_wal_concurrent_threads_and_lock_contention() {
    // 1. Concurrent isolated WAL writers + readers across 4 threads (TSan target)
    std::atomic<bool> failed{false};
    std::vector<std::thread> workers;
    workers.reserve(4u);
    for (int t = 0; t < 4; ++t) {
        workers.emplace_back([&, t]() {
            const std::string path = make_temp_wal_path(("_mt_" + std::to_string(t) + ".wal").c_str());
            for (int iter = 0; iter < 5; ++iter) {
                ::unlink(path.c_str());
                tv_rec_wal_t* wal = nullptr;
                if (tv_rec_wal_open(path.c_str(), &wal) != TV_REC_OK || wal == nullptr) {
                    failed.store(true);
                    break;
                }
                for (int i = 0; i < 4; ++i) {
                    const auto f = make_fix(1767254400000LL + static_cast<int64_t>(i) * 1000LL,
                                            52.5145 + static_cast<double>(t) * 0.001,
                                            13.3501 + static_cast<double>(i) * 0.0001);
                    if (tv_rec_wal_append_fix(wal, &f) != TV_REC_OK) {
                        failed.store(true);
                    }
                }
                if (tv_rec_wal_close(wal) != TV_REC_OK) {
                    failed.store(true);
                }
                tv_rec_wal_recovery_t rec{};
                if (tv_rec_wal_recover(path.c_str(), 30000, &rec) != TV_REC_OK || rec.fix_count != 4u) {
                    failed.store(true);
                }
                tv_rec_wal_recovery_free(&rec);
            }
            ::unlink(path.c_str());
        });
    }
    for (auto& w : workers) {
        w.join();
    }
    EXPECT_TRUE(!failed.load());

    // 2. Concurrent exclusive-writer lock contention on a single shared WAL inode
    const std::string shared_path = make_temp_wal_path("_shared_race.wal");
    std::atomic<int> winners{0};
    std::atomic<int> rejected{0};
    std::vector<std::thread> racers;
    racers.reserve(4u);
    for (int t = 0; t < 4; ++t) {
        racers.emplace_back([&]() {
            tv_rec_wal_t* wal = nullptr;
            const tv_rec_status_t st = tv_rec_wal_open(shared_path.c_str(), &wal);
            if (st == TV_REC_OK && wal != nullptr) {
                winners.fetch_add(1);
                const auto f = make_fix(1767254400000LL, 52.5145, 13.3501);
                if (tv_rec_wal_append_fix(wal, &f) != TV_REC_OK) {
                    failed.store(true);
                }
                if (tv_rec_wal_close(wal) != TV_REC_OK) {
                    failed.store(true);
                }
            } else if (st == TV_REC_ERR_IO && wal == nullptr) {
                rejected.fetch_add(1);
            } else {
                failed.store(true);
            }
        });
    }
    for (auto& r : racers) {
        r.join();
    }
    EXPECT_TRUE(!failed.load());
    EXPECT_TRUE(winners.load() >= 1 && winners.load() + rejected.load() == 4);
    ::unlink(shared_path.c_str());
}

} // namespace

int main(int argc, char** argv) {
    try {
        test_wal_roundtrip_and_idempotent_recovery();
        test_wal_hypothesis1_corrupt_tail_truncation();
        test_wal_oem_kill_gap_creates_new_segment();
        test_wal_unsupported_version_rejected();
        test_wal_rejects_second_concurrent_writer();
        test_wal_concurrent_threads_and_lock_contention();
        if (argc > 1) {
            test_wal_v1_golden_fixture(argv[1]);
        } else {
            std::fprintf(stderr, "FAIL: missing wal_v1_golden.bin path argument\n");
            ++g_failures;
        }

        if (g_failures != 0) {
            std::fprintf(stderr, "test_wal: %d failure(s)\n", g_failures);
            return EXIT_FAILURE;
        }
        std::printf("test_wal: PASS\n");
        return EXIT_SUCCESS;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "FAIL: uncaught exception: %s\n", e.what());
        return EXIT_FAILURE;
    }
}
