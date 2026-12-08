#include "tv_rec_core.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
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

void test_raw_and_rle_blocks() {
    // Raw block frame: magic + FHD(single_segment=1, fcs=5) + block_hdr(last=1, type=0, size=5) + "hello"
    const uint8_t raw_frame[] = {
        0x28, 0xB5, 0x2F, 0xFD,
        0x20, 0x05,
        0x29, 0x00, 0x00,
        'h', 'e', 'l', 'l', 'o'
    };
    tv_rec_buffer_t out{};
    EXPECT_EQ(tv_rec_zstd_decompress(raw_frame, sizeof(raw_frame), 64u, &out), TV_REC_OK);
    EXPECT_EQ(out.len, 5u);
    if (out.len == 5u) {
        EXPECT_TRUE(std::memcmp(out.data, "hello", 5u) == 0);
    }
    tv_rec_buffer_free(&out);

    // RLE block frame: 100 copies of 'A'
    const uint8_t rle_frame[] = {
        0x28, 0xB5, 0x2F, 0xFD,
        0x20, 100,
        static_cast<uint8_t>((100u << 3u) | (1u << 1u) | 1u),
        static_cast<uint8_t>((100u << 3u) >> 8u),
        0x00,
        'A'
    };
    EXPECT_EQ(tv_rec_zstd_decompress(rle_frame, sizeof(rle_frame), 128u, &out), TV_REC_OK);
    EXPECT_EQ(out.len, 100u);
    if (out.len == 100u) {
        for (size_t i = 0; i < 100u; ++i) {
            EXPECT_EQ(out.data[i], static_cast<uint8_t>('A'));
        }
    }
    tv_rec_buffer_free(&out);

    // Bomb / max_out_bytes guard rejects frame exceeding caller cap
    EXPECT_EQ(tv_rec_zstd_decompress(rle_frame, sizeof(rle_frame), 50u, &out), TV_REC_ERR_CORRUPT_DATA);
    EXPECT_TRUE(out.data == nullptr && out.len == 0u);
}

void test_corrupt_and_invalid_inputs() {
    tv_rec_buffer_t out{};
    EXPECT_EQ(tv_rec_zstd_decompress(nullptr, 10u, 1024u, &out), TV_REC_ERR_INVALID_ARG);
    const uint8_t bad_magic[] = {0x00, 0x01, 0x02, 0x03, 0x04};
    EXPECT_EQ(tv_rec_zstd_decompress(bad_magic, sizeof(bad_magic), 1024u, &out), TV_REC_ERR_CORRUPT_DATA);
    EXPECT_EQ(tv_rec_zstd_decompress(bad_magic, 2u, 1024u, &out), TV_REC_ERR_INVALID_ARG);
    EXPECT_EQ(tv_rec_zstd_decompress(bad_magic, sizeof(bad_magic), 0u, &out), TV_REC_ERR_INVALID_ARG);
}

void test_real_zstd_compressed_payloads() {
    // Generated with `zstd -15 --check` on a 32-record TVHX binary (408 bytes) with Huffman + FSE + XXH64.
    static const uint8_t kRealZstdTvhx[] = {
        0x28, 0xb5, 0x2f, 0xfd, 0x04, 0x60, 0xf5, 0x04, 0x00, 0xf2, 0x8a, 0x20, 0x23, 0x50, 0x55, 0xd2,
        0x18, 0x54, 0xc7, 0x3c, 0x1a, 0x7a, 0x28, 0x2c, 0x99, 0x99, 0x61, 0x54, 0xa9, 0xe9, 0x8d, 0x73,
        0x3e, 0x4f, 0xff, 0x2e, 0xff, 0xdb, 0xff, 0xe9, 0x59, 0x97, 0xff, 0x8f, 0xae, 0x96, 0x3b, 0xa5,
        0x24, 0x23, 0x21, 0x95, 0xcf, 0xf6, 0xb1, 0x91, 0x79, 0xbc, 0xab, 0x63, 0x55, 0xcb, 0x67, 0xe2,
        0xd8, 0x88, 0x36, 0xde, 0x93, 0xb1, 0x36, 0x8c, 0x4f, 0x76, 0xb1, 0x71, 0x59, 0xbc, 0xaa, 0x62,
        0x4d, 0x14, 0x9f, 0x68, 0x62, 0xe3, 0x91, 0x78, 0x5b, 0xc4, 0xca, 0x20, 0x3e, 0xd7, 0xc3, 0x46,
        0xd5, 0xf0, 0xa6, 0x85, 0x15, 0x25, 0x7c, 0x1e, 0x84, 0x8d, 0xed, 0xe0, 0x65, 0x06, 0xeb, 0x2a,
        0xf8, 0x54, 0x03, 0x1b, 0x53, 0xc0, 0x8b, 0x6e, 0x3d, 0x02, 0x27, 0x0a, 0x28, 0x49, 0x05, 0x28,
        0x49, 0x61, 0x50, 0x0d, 0x13, 0x9b, 0x47, 0x75, 0x98, 0xc0, 0x45, 0x16, 0x90, 0x4a, 0x1f, 0xa8,
        0x10, 0x18, 0x41, 0xdf, 0xff, 0x0c, 0xf0, 0x95, 0xcd, 0x10, 0xc6, 0xcb, 0x03, 0x81, 0x05, 0x92,
        0xa9, 0x42, 0xb2, 0xea, 0x99, 0x4c, 0x01, 0xdb, 0x0f, 0xf1, 0xc7
    };
    tv_rec_buffer_t out{};
    EXPECT_EQ(tv_rec_zstd_decompress(kRealZstdTvhx, sizeof(kRealZstdTvhx), 4096u, &out), TV_REC_OK);
    EXPECT_EQ(out.len, 408u);
    if (out.len == 408u) {
        EXPECT_TRUE(std::memcmp(out.data, "TVHX", 4u) == 0);
        // Check first and last record elevation_m (150 and 150 + (31%7)*5 = 165)
        const int16_t elev0 = static_cast<int16_t>(
            static_cast<uint16_t>(out.data[24 + 8]) | (static_cast<uint16_t>(out.data[24 + 9]) << 8u));
        const int16_t elev31 = static_cast<int16_t>(
            static_cast<uint16_t>(out.data[24 + 31 * 12 + 8]) |
            (static_cast<uint16_t>(out.data[24 + 31 * 12 + 9]) << 8u));
        EXPECT_EQ(elev0, 150);
        EXPECT_EQ(elev31, 165);
    }
    tv_rec_buffer_free(&out);

    // Mutated XXH64 checksum must be rejected
    std::vector<uint8_t> bad_chk(kRealZstdTvhx, kRealZstdTvhx + sizeof(kRealZstdTvhx));
    bad_chk.back() ^= 0xFFu;
    EXPECT_EQ(tv_rec_zstd_decompress(bad_chk.data(), bad_chk.size(), 4096u, &out), TV_REC_ERR_CORRUPT_DATA);
    tv_rec_buffer_free(&out);

    // Generated with `zstd -1 --check` on 5000 copies of 'A' (exercises predefined ML table + rep offset)
    static const uint8_t kRealZstdRle[] = {
        0x28, 0xb5, 0x2f, 0xfd, 0x04, 0x48, 0x4d, 0x00, 0x00, 0x10, 0x41,
        0x41, 0x01, 0x00, 0x83, 0xd3, 0x03, 0x2c, 0xd0, 0xb3, 0x14, 0xae
    };
    EXPECT_EQ(tv_rec_zstd_decompress(kRealZstdRle, sizeof(kRealZstdRle), 8192u, &out), TV_REC_OK);
    EXPECT_EQ(out.len, 5000u);
    if (out.len == 5000u) {
        for (size_t i = 0; i < 5000u; ++i) {
            if (out.data[i] != static_cast<uint8_t>('A')) {
                EXPECT_EQ(out.data[i], static_cast<uint8_t>('A'));
                break;
            }
        }
    }
    tv_rec_buffer_free(&out);
}

int run_tests(int argc, char** argv) {
    test_raw_and_rle_blocks();
    test_corrupt_and_invalid_inputs();
    test_real_zstd_compressed_payloads();

    // Optional live pair test: argv[1]=compressed.zst, argv[2]=raw.bin
    if (argc == 3) {
        auto read_file = [](const char* path) -> std::vector<uint8_t> {
            std::FILE* f = std::fopen(path, "rb");
            if (!f) return {};
            std::fseek(f, 0, SEEK_END);
            const long sz = std::ftell(f);
            std::fseek(f, 0, SEEK_SET);
            if (sz <= 0) { std::fclose(f); return {}; }
            std::vector<uint8_t> buf(static_cast<size_t>(sz));
            const size_t n = std::fread(buf.data(), 1u, buf.size(), f);
            std::fclose(f);
            buf.resize(n);
            return buf;
        };
        const auto comp = read_file(argv[1]);
        const auto raw = read_file(argv[2]);
        EXPECT_TRUE(!comp.empty() && !raw.empty());
        tv_rec_buffer_t decoded{};
        constexpr size_t kMaxTestZstdBytes = size_t{64} * 1024u * 1024u;
        EXPECT_EQ(tv_rec_zstd_decompress(comp.data(), comp.size(), kMaxTestZstdBytes, &decoded), TV_REC_OK);
        EXPECT_EQ(decoded.len, raw.size());
        if (decoded.len == raw.size()) {
            EXPECT_TRUE(std::memcmp(decoded.data, raw.data(), raw.size()) == 0);
        }
        tv_rec_buffer_free(&decoded);

        // Mutating checksum byte must fail
        auto corrupted = comp;
        corrupted.back() ^= 0xFFu;
        EXPECT_EQ(tv_rec_zstd_decompress(corrupted.data(), corrupted.size(), kMaxTestZstdBytes, &decoded),
                  TV_REC_ERR_CORRUPT_DATA);
        tv_rec_buffer_free(&decoded);
    }

    if (g_failures != 0) {
        std::fprintf(stderr, "test_zstd: %d failure(s)\n", g_failures);
        return EXIT_FAILURE;
    }
    std::printf("test_zstd: PASS\n");
    return EXIT_SUCCESS;
}

} // namespace

int main(int argc, char** argv) {
    try {
        return run_tests(argc, argv);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "test_zstd: uncaught exception: %s\n", e.what());
        return EXIT_FAILURE;
    }
}
