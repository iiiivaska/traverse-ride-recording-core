#include "archive_import.h"

#include <cstddef>
#include <cstdint>

namespace {

struct DispatchStats {
    size_t tracks_emitted = 0u;
    tv_rec_status_t status = TV_REC_OK;
    bool gzip_path_attempted = false;
};

tv_rec_status_t count_or_discard_track(int, const int64_t*, size_t, void* raw) {
    if (raw != nullptr) {
        ++static_cast<DispatchStats*>(raw)->tracks_emitted;
    }
    return TV_REC_OK;
}

DispatchStats fuzz_dispatch_one(const uint8_t* data, size_t size) {
    DispatchStats stats{};
    if (data == nullptr || size == 0u) {
        return stats;
    }

    const uint8_t selector = data[0] & 0x07u;
    const uint8_t* payload = data + 1u;
    const size_t payload_len = size - 1u;

    tv_rec_parsed_track_t track{};
    if (selector == 0u) {
        stats.status = tv_rec_parse_fit_bytes(payload, payload_len, &track);
        if (stats.status == TV_REC_OK) {
            ++stats.tracks_emitted;
        }
        tv_rec_parsed_track_free(&track);
    } else if (selector == 1u) {
        stats.status = tv_rec_parse_gpx_bytes(payload, payload_len, &track);
        if (stats.status == TV_REC_OK) {
            ++stats.tracks_emitted;
        }
        tv_rec_parsed_track_free(&track);
    } else if (selector == 2u) {
        stats.status = tv_rec_parse_tcx_bytes(payload, payload_len, &track);
        if (stats.status == TV_REC_OK) {
            ++stats.tracks_emitted;
        }
        tv_rec_parsed_track_free(&track);
    } else {
        using namespace traverse::rec::detail;
        ImportContext context{count_or_discard_track, &stats};
        if (selector == 3u || selector == 7u) {
            stats.status = tv_rec_stream_zip_bytes(payload, payload_len, import_archive_entry, &context);
        } else {
            // Exercise member mutations independently of the outer ZIP CRC.
            constexpr const char* paths[] = {"activities/a.fit.gz", "activities/a.gpx.gz", "activities/a.tcx.gz"};
            tv_rec_zip_entry_info_t entry{};
            entry.path = paths[selector - 4u];
            entry.compressed_size = entry.uncompressed_size = payload_len;
            stats.gzip_path_attempted = true;
            stats.status = import_archive_entry(&entry, payload, payload_len, &context);
        }
    }
    return stats;
}

} // namespace

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) {
    (void)fuzz_dispatch_one(data, size);
    return 0;
}

#ifndef TV_REC_HAS_LIBFUZZER
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <vector>

namespace {

int run_smoke(int argc, char** argv) {
    namespace fs = std::filesystem;

    size_t replayed_seeds = 0u;
    size_t gzip_ok_tracks = 0u;
    size_t gzip_rejected = 0u;
    size_t zip_ok_tracks = 0u;

    std::vector<fs::path> seed_files;
    for (int i = 1; i < argc; ++i) {
        const fs::path arg(argv[i]);
        std::error_code ec;
        if (fs::is_directory(arg, ec)) {
            for (const auto& entry : fs::directory_iterator(arg, ec)) {
                if (entry.is_regular_file(ec)) {
                    seed_files.push_back(entry.path());
                }
            }
        } else if (fs::is_regular_file(arg, ec)) {
            seed_files.push_back(arg);
        } else {
            std::fprintf(stderr, "FAIL: seed corpus path not found: %s\n", argv[i]);
            return EXIT_FAILURE;
        }
    }
    std::sort(seed_files.begin(), seed_files.end());

    for (const auto& path : seed_files) {
        std::ifstream ifs(path, std::ios::binary);
        if (!ifs.good()) {
            std::fprintf(stderr, "FAIL: unable to read seed file: %s\n", path.c_str());
            return EXIT_FAILURE;
        }
        const std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(ifs)),
                                         std::istreambuf_iterator<char>());
        const DispatchStats st = fuzz_dispatch_one(bytes.data(), bytes.size());
        ++replayed_seeds;
        if (st.gzip_path_attempted) {
            if (st.status == TV_REC_OK && st.tracks_emitted > 0u) {
                gzip_ok_tracks += st.tracks_emitted;
            } else if (st.status != TV_REC_OK) {
                ++gzip_rejected;
            }
        } else if (!bytes.empty() && ((bytes[0] & 0x07u) == 3u || (bytes[0] & 0x07u) == 7u)) {
            if (st.status == TV_REC_OK && st.tracks_emitted > 0u) {
                zip_ok_tracks += st.tracks_emitted;
            } else if (st.status != TV_REC_OK) {
                ++gzip_rejected;
            }
        }
    }

    if (argc > 1) {
        if (replayed_seeds < 6u) {
            std::fprintf(stderr, "FAIL: expected >= 6 seed corpus files, got %zu\n", replayed_seeds);
            return EXIT_FAILURE;
        }
        if (gzip_ok_tracks < 3u) {
            std::fprintf(stderr,
                         "FAIL: expected inflate_gzip to decode >= 3 (.fit.gz/.gpx.gz/.tcx.gz) seeds, got %zu\n",
                         gzip_ok_tracks);
            return EXIT_FAILURE;
        }
        if (gzip_rejected < 1u) {
            std::fprintf(stderr,
                         "FAIL: expected inflate_gzip to reject >= 1 negative gzip-bomb seed, got %zu\n",
                         gzip_rejected);
            return EXIT_FAILURE;
        }
        if (zip_ok_tracks < 3u) {
            std::fprintf(stderr,
                         "FAIL: expected zip-gzip-activities seed to decode >= 3 gzip entries, got %zu\n",
                         zip_ok_tracks);
            return EXIT_FAILURE;
        }
    }

    uint64_t rng = 0x123456789ABCDEF0ULL;
    auto next_u64 = [&]() -> uint64_t {
        rng += 0x9E3779B97F4A7C15ULL;
        uint64_t z = rng;
        z = (z ^ (z >> 30u)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27u)) * 0x94D049BB133111EBULL;
        return z ^ (z >> 31u);
    };

    std::vector<uint8_t> buf;
    for (int iter = 0; iter < 1500; ++iter) {
        const size_t n = 1u + static_cast<size_t>(next_u64() % 256u);
        buf.resize(n);
        for (size_t i = 0; i < n; ++i) {
            buf[i] = static_cast<uint8_t>(next_u64() & 0xFFu);
        }
        (void)LLVMFuzzerTestOneInput(buf.data(), buf.size());
    }
    std::printf(
        "fuzz_parsers_smoke: PASS (replayed=%zu seeds, inflate_gzip_ok=%zu, zip_gzip_ok=%zu, "
        "gzip_rejected=%zu, 1500 mutated inputs, 0 crashes/ASan/UBSan)\n",
        replayed_seeds, gzip_ok_tracks, zip_ok_tracks, gzip_rejected
    );
    return EXIT_SUCCESS;
}

} // namespace

int main(int argc, char** argv) {
    try {
        return run_smoke(argc, argv);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "FAIL: uncaught exception in fuzz_parsers_smoke: %s\n", e.what());
        return EXIT_FAILURE;
    } catch (...) {
        std::fprintf(stderr, "FAIL: uncaught unknown exception in fuzz_parsers_smoke\n");
        return EXIT_FAILURE;
    }
}
#endif
