#include "archive_import.h"

#include <cstddef>
#include <cstdint>

namespace {

tv_rec_status_t discard_track(int, const int64_t*, size_t, void*) {
    return TV_REC_OK;
}

} // namespace

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) {
    if (data == nullptr || size == 0u) {
        return 0;
    }

    const uint8_t selector = data[0] & 0x07u;
    const uint8_t* payload = data + 1u;
    const size_t payload_len = size - 1u;

    tv_rec_parsed_track_t track{};
    if (selector == 0u) {
        (void)tv_rec_parse_fit_bytes(payload, payload_len, &track);
        tv_rec_parsed_track_free(&track);
    } else if (selector == 1u) {
        (void)tv_rec_parse_gpx_bytes(payload, payload_len, &track);
        tv_rec_parsed_track_free(&track);
    } else if (selector == 2u) {
        (void)tv_rec_parse_tcx_bytes(payload, payload_len, &track);
        tv_rec_parsed_track_free(&track);
    } else {
        using namespace traverse::rec::detail;
        ImportContext context{discard_track, nullptr};
        if (selector == 3 || selector == 7) {
            (void)tv_rec_stream_zip_bytes(payload, payload_len, import_archive_entry, &context);
        } else {
            // Exercise member mutations independently of the outer ZIP CRC.
            constexpr const char* paths[] = {"activities/a.fit.gz", "activities/a.gpx.gz", "activities/a.tcx.gz"};
            tv_rec_zip_entry_info_t entry{};
            entry.path = paths[selector - 4];
            entry.compressed_size = entry.uncompressed_size = payload_len;
            (void)import_archive_entry(&entry, payload, payload_len, &context);
        }
    }
    return 0;
}

#ifndef TV_REC_HAS_LIBFUZZER
#include <cstdio>
#include <vector>

// Standalone deterministic corpus-mutation smoke driver under ASan/UBSan
int main() {
    uint64_t rng = 0x123456789ABCDEF0ULL;
    auto next_u64 = [&]() -> uint64_t {
        rng += 0x9E3779B97F4A7C15ULL;
        uint64_t z = rng;
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
        return z ^ (z >> 31);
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
    std::printf("fuzz_parsers_smoke: PASS (1500 mutated inputs, 0 crashes/ASan/UBSan)\n");
    return 0;
}
#endif
