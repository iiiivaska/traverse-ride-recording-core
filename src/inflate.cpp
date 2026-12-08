#include "rec_internal.h"

#include <array>
#include <chrono>
#include <cstdint>
#include <limits>
#include <new>
#include <vector>

namespace traverse::rec::detail {

namespace {

constexpr int kMaxBits = 15;
constexpr int kMaxLitLenSyms = 288;
constexpr int kMaxDistSyms = 32;

struct BitReader {
    const uint8_t* data;
    size_t len;
    size_t pos;
    uint64_t buf;
    int count;

    BitReader(const uint8_t* d, size_t n) noexcept
        : data(d), len(n), pos(0u), buf(0ull), count(0) {}

    bool ensure(int nbits) noexcept {
        while (count < nbits) {
            if (pos >= len) {
                return false;
            }
            buf |= static_cast<uint64_t>(data[pos++]) << count;
            count += 8;
        }
        return true;
    }

    bool read_bits(int nbits, uint32_t& out) noexcept {
        if (nbits == 0) {
            out = 0u;
            return true;
        }
        if (!ensure(nbits)) {
            return false;
        }
        out = static_cast<uint32_t>(buf & ((1ull << nbits) - 1ull));
        buf >>= nbits;
        count -= nbits;
        return true;
    }

    void align_to_byte() noexcept {
        const int discard = count & 7;
        buf >>= discard;
        count -= discard;
    }

    bool read_aligned_u16_le(uint16_t& out) noexcept {
        uint32_t v = 0u;
        if (!read_bits(16, v)) {
            return false;
        }
        out = static_cast<uint16_t>(v);
        return true;
    }

    bool read_aligned_byte(uint8_t& out) noexcept {
        uint32_t v = 0u;
        if (!read_bits(8, v)) {
            return false;
        }
        out = static_cast<uint8_t>(v);
        return true;
    }
};

struct HuffmanTree {
    std::array<int, kMaxBits + 1> count{};
    std::array<uint16_t, kMaxLitLenSyms> symbols{};
    int num_symbols = 0;

    bool build(const uint8_t* lengths, int nsyms, bool allow_empty = false) noexcept {
        count.fill(0);
        num_symbols = nsyms;
        for (int i = 0; i < nsyms; ++i) {
            if (lengths[i] > kMaxBits) {
                return false;
            }
            ++count[lengths[i]];
        }

        if (count[0] == nsyms) {
            return allow_empty;
        }

        int left = 1;
        for (int bits = 1; bits <= kMaxBits; ++bits) {
            left <<= 1;
            left -= count[bits];
            if (left < 0) {
                return false; // Oversubscribed Huffman tree
            }
        }
        // For non-single-symbol trees, disallow under-subscribed trees unless single-code distance
        if (left > 0 && !(allow_empty && (nsyms - count[0] == 1))) {
            // Note: RFC 1951 allows incomplete single-code trees in dynamic distance alphabets
            if (nsyms - count[0] != 1) {
                return false;
            }
        }

        std::array<int, kMaxBits + 1> offs{};
        offs[1] = 0;
        for (int bits = 1; bits < kMaxBits; ++bits) {
            offs[bits + 1] = offs[bits] + count[bits];
        }

        for (int sym = 0; sym < nsyms; ++sym) {
            const uint8_t len = lengths[sym];
            if (len != 0u) {
                symbols[static_cast<size_t>(offs[len]++)] = static_cast<uint16_t>(sym);
            }
        }
        return true;
    }

    bool decode(BitReader& br, uint16_t& out_sym) const noexcept {
        int code = 0;
        int first = 0;
        int index = 0;
        for (int bits = 1; bits <= kMaxBits; ++bits) {
            uint32_t bit = 0u;
            if (!br.read_bits(1, bit)) {
                return false;
            }
            code |= static_cast<int>(bit);
            const int cnt = count[bits];
            if (code - cnt < first) {
                const size_t sym_idx = static_cast<size_t>(index) + static_cast<size_t>(code - first);
                out_sym = symbols[sym_idx];
                return true;
            }
            index += cnt;
            first += cnt;
            first <<= 1;
            code <<= 1;
        }
        return false;
    }
};

bool build_fixed_trees(HuffmanTree& litlen, HuffmanTree& dist) noexcept {
    uint8_t ll_lens[kMaxLitLenSyms];
    for (int i = 0; i <= 143; ++i) ll_lens[i] = 8u;
    for (int i = 144; i <= 255; ++i) ll_lens[i] = 9u;
    for (int i = 256; i <= 279; ++i) ll_lens[i] = 7u;
    for (int i = 280; i <= 287; ++i) ll_lens[i] = 8u;

    uint8_t d_lens[kMaxDistSyms];
    for (int i = 0; i < kMaxDistSyms; ++i) d_lens[i] = 5u;

    return litlen.build(ll_lens, kMaxLitLenSyms) && dist.build(d_lens, kMaxDistSyms);
}

bool build_dynamic_trees(BitReader& br, HuffmanTree& litlen, HuffmanTree& dist) noexcept {
    uint32_t hlit_raw = 0u;
    uint32_t hdist_raw = 0u;
    uint32_t hclen_raw = 0u;
    if (!br.read_bits(5, hlit_raw) || !br.read_bits(5, hdist_raw) || !br.read_bits(4, hclen_raw)) {
        return false;
    }
    const int nlen = static_cast<int>(hlit_raw) + 257;
    const int ndist = static_cast<int>(hdist_raw) + 1;
    const int ncode = static_cast<int>(hclen_raw) + 4;
    if (nlen > 286 || ndist > 30) {
        return false;
    }

    static constexpr int kOrder[19] = {
        16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15
    };
    uint8_t code_lens[19] = {};
    for (int i = 0; i < ncode; ++i) {
        uint32_t v = 0u;
        if (!br.read_bits(3, v)) {
            return false;
        }
        code_lens[kOrder[i]] = static_cast<uint8_t>(v);
    }

    HuffmanTree code_tree;
    if (!code_tree.build(code_lens, 19)) {
        return false;
    }

    uint8_t lengths[286 + 30] = {};
    const int total = nlen + ndist;
    int idx = 0;
    while (idx < total) {
        uint16_t sym = 0u;
        if (!code_tree.decode(br, sym)) {
            return false;
        }
        if (sym < 16u) {
            lengths[idx++] = static_cast<uint8_t>(sym);
        } else {
            uint8_t val = 0u;
            int repeat = 0;
            uint32_t extra = 0u;
            if (sym == 16u) {
                if (idx == 0) {
                    return false;
                }
                val = lengths[idx - 1];
                if (!br.read_bits(2, extra)) {
                    return false;
                }
                repeat = 3 + static_cast<int>(extra);
            } else if (sym == 17u) {
                if (!br.read_bits(3, extra)) {
                    return false;
                }
                repeat = 3 + static_cast<int>(extra);
            } else if (sym == 18u) {
                if (!br.read_bits(7, extra)) {
                    return false;
                }
                repeat = 11 + static_cast<int>(extra);
            } else {
                return false;
            }
            if (idx + repeat > total) {
                return false;
            }
            for (int r = 0; r < repeat; ++r) {
                lengths[idx++] = val;
            }
        }
    }

    if (lengths[256] == 0u) {
        return false; // End-of-block symbol must have a valid code
    }

    return litlen.build(lengths, nlen) && dist.build(lengths + nlen, ndist, true);
}

using Clock = std::chrono::steady_clock;

tv_rec_status_t inflate_member(const uint8_t* src, size_t src_len, size_t effective_limit,
                               Clock::time_point deadline, std::vector<uint8_t>& out,
                               size_t& consumed) noexcept {
    const size_t member_start = out.size();

    static constexpr uint16_t kLenBase[29] = {
        3,  4,  5,  6,  7,  8,  9,  10, 11,  13,  15,  17,  19,  23, 27,
        31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258
    };
    static constexpr uint8_t kLenExtra[29] = {
        0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2,
        2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0
    };
    static constexpr uint16_t kDistBase[30] = {
        1,    2,    3,    4,    5,    7,    9,    13,    17,    25,
        33,   49,   65,   97,   129,  193,  257,  385,   513,   769,
        1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577
    };
    static constexpr uint8_t kDistExtra[30] = {
        0, 0, 0, 0, 1, 1, 2, 2, 3,  3,  4,  4,  5,  5,  6,
        6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13
    };

    try {
        BitReader br(src, src_len);
        uint32_t bfinal = 0u;
        uint32_t block_count = 0u;
        uint32_t empty_block_streak = 0u;
        do {
            // INVARIANT (ADR-003 §2.4): enforce <= 5s parse timeout and block empty-block CPU DoS.
            if ((++block_count & 1023u) == 0u && std::chrono::steady_clock::now() > deadline) {
                out.clear();
                return TV_REC_ERR_CORRUPT_DATA;
            }
            const size_t out_before_block = out.size();
            uint32_t btype = 0u;
            if (!br.read_bits(1, bfinal) || !br.read_bits(2, btype)) {
                out.clear();
                return TV_REC_ERR_CORRUPT_DATA;
            }

            if (btype == 0u) {
                br.align_to_byte();
                uint16_t len = 0u;
                uint16_t nlen = 0u;
                if (!br.read_aligned_u16_le(len) || !br.read_aligned_u16_le(nlen)) {
                    out.clear();
                    return TV_REC_ERR_CORRUPT_DATA;
                }
                if (static_cast<uint16_t>(len ^ 0xFFFFu) != nlen) {
                    out.clear();
                    return TV_REC_ERR_CORRUPT_DATA;
                }
                if (len > effective_limit || out.size() > effective_limit - len) {
                    out.clear();
                    return TV_REC_ERR_CORRUPT_DATA;
                }
                for (uint16_t i = 0; i < len; ++i) {
                    uint8_t byte = 0u;
                    if (!br.read_aligned_byte(byte)) {
                        out.clear();
                        return TV_REC_ERR_CORRUPT_DATA;
                    }
                    out.push_back(byte);
                }
            } else if (btype == 1u || btype == 2u) {
                HuffmanTree litlen;
                HuffmanTree dist;
                const bool ok = (btype == 1u) ? build_fixed_trees(litlen, dist)
                                              : build_dynamic_trees(br, litlen, dist);
                if (!ok) {
                    out.clear();
                    return TV_REC_ERR_CORRUPT_DATA;
                }

                uint32_t sym_count = 0u;
                for (;;) {
                    if ((++sym_count & 65535u) == 0u &&
                        std::chrono::steady_clock::now() > deadline) {
                        out.clear();
                        return TV_REC_ERR_CORRUPT_DATA;
                    }
                    uint16_t sym = 0u;
                    if (!litlen.decode(br, sym)) {
                        out.clear();
                        return TV_REC_ERR_CORRUPT_DATA;
                    }
                    if (sym < 256u) {
                        if (out.size() >= effective_limit) {
                            out.clear();
                            return TV_REC_ERR_CORRUPT_DATA;
                        }
                        out.push_back(static_cast<uint8_t>(sym));
                    } else if (sym == 256u) {
                        break;
                    } else if (sym <= 285u) {
                        const int lidx = static_cast<int>(sym) - 257;
                        uint32_t extra_len = 0u;
                        if (!br.read_bits(kLenExtra[lidx], extra_len)) {
                            out.clear();
                            return TV_REC_ERR_CORRUPT_DATA;
                        }
                        const size_t match_len =
                            static_cast<size_t>(kLenBase[lidx]) + static_cast<size_t>(extra_len);

                        uint16_t dsym = 0u;
                        if (!dist.decode(br, dsym) || dsym >= 30u) {
                            out.clear();
                            return TV_REC_ERR_CORRUPT_DATA;
                        }
                        uint32_t extra_dist = 0u;
                        if (!br.read_bits(kDistExtra[dsym], extra_dist)) {
                            out.clear();
                            return TV_REC_ERR_CORRUPT_DATA;
                        }
                        const size_t match_dist =
                            static_cast<size_t>(kDistBase[dsym]) + static_cast<size_t>(extra_dist);

                        if (match_dist == 0u || match_dist > out.size() - member_start) {
                            out.clear();
                            return TV_REC_ERR_CORRUPT_DATA;
                        }
                        if (match_len > effective_limit ||
                            out.size() > effective_limit - match_len) {
                            out.clear();
                            return TV_REC_ERR_CORRUPT_DATA;
                        }
                        for (size_t i = 0; i < match_len; ++i) {
                            const uint8_t b = out[out.size() - match_dist];
                            out.push_back(b);
                        }
                    } else {
                        out.clear();
                        return TV_REC_ERR_CORRUPT_DATA;
                    }
                }
            } else {
                out.clear();
                return TV_REC_ERR_CORRUPT_DATA;
            }

            if (out.size() == out_before_block) {
                if (++empty_block_streak > 1024u) {
                    out.clear();
                    return TV_REC_ERR_CORRUPT_DATA;
                }
            } else {
                empty_block_streak = 0u;
            }
        } while (bfinal == 0u);
        consumed = br.pos;
    } catch (const std::bad_alloc&) {
        out.clear();
        return TV_REC_ERR_OUT_OF_MEMORY;
    } catch (...) {
        out.clear();
        return TV_REC_ERR_CORRUPT_DATA;
    }

    return TV_REC_OK;
}

size_t gzip_header_size(const uint8_t* bytes, size_t length) noexcept {
    if (length < 10 || bytes[0] != 0x1f || bytes[1] != 0x8b || bytes[2] != 8) return 0;
    const auto flags = bytes[3];
    if (flags & 0xe0) return 0;
    size_t pos = 10;
    if (flags & 4) {
        if (length - pos < 2) return 0;
        const auto extra = read_u16_le(bytes + pos);
        pos += 2;
        if (length - pos < extra) return 0;
        pos += extra;
    }
    for (const int flag : {8, 16}) {
        if (!(flags & flag)) continue;
        const auto* end = static_cast<const uint8_t*>(std::memchr(bytes + pos, 0, length - pos));
        if (!end) return 0;
        pos = static_cast<size_t>(end - bytes) + 1;
    }
    if (flags & 2) {
        if (length - pos < 2 || read_u16_le(bytes + pos) != static_cast<uint16_t>(crc32_ieee(bytes, pos)))
            return 0;
        pos += 2;
    }
    return pos;
}

} // namespace

tv_rec_status_t inflate_raw_deflate(const uint8_t* src, size_t src_len, size_t max_out_bytes,
                                    uint64_t max_ratio, std::vector<uint8_t>& out) noexcept {
    out.clear();
    if (!src && src_len) return TV_REC_ERR_INVALID_ARG;
    size_t effective_limit = max_out_bytes;
    if (max_ratio > 0ull) {
        if (src_len == 0u) {
            effective_limit = 0u;
        } else if (static_cast<uint64_t>(src_len) <=
                   static_cast<uint64_t>(std::numeric_limits<size_t>::max()) / max_ratio) {
            const auto ratio_cap = static_cast<size_t>(static_cast<uint64_t>(src_len) * max_ratio);
            if (ratio_cap < effective_limit) {
                effective_limit = ratio_cap;
            }
        }
    }
    size_t consumed = 0;
    return inflate_member(src, src_len, effective_limit, Clock::now() + std::chrono::seconds(5), out, consumed);
}

tv_rec_status_t inflate_gzip(const uint8_t* bytes, size_t length, size_t max_output,
                             std::vector<uint8_t>& out) noexcept {
    out.clear();
    const auto deadline = Clock::now() + std::chrono::seconds(5);
    size_t pos = 0;
    do {
        if (length - pos < 18 || Clock::now() > deadline) return TV_REC_ERR_CORRUPT_DATA;
        const auto header = gzip_header_size(bytes + pos, length - pos - 8);
        if (!header) return TV_REC_ERR_CORRUPT_DATA;
        pos += header;
        const size_t start = out.size();
        size_t used = 0;
        auto status = inflate_member(bytes + pos, length - pos - 8, max_output, deadline, out, used);
        if (status != TV_REC_OK) return status;
        pos += used;
        const size_t size = out.size() - start;
        if (size > used * uint64_t{TV_REC_ZIP_MAX_COMPRESSION_RATIO} ||
            size != read_u32_le(bytes + pos + 4) ||
            crc32_ieee(size ? out.data() + start : nullptr, size) != read_u32_le(bytes + pos))
            return TV_REC_ERR_CORRUPT_DATA;
        pos += 8;
    } while (pos < length);
    return TV_REC_OK;
}

} // namespace traverse::rec::detail
