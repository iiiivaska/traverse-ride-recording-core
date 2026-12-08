#include "rec_internal.h"
#include "tv_rec_core.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <new>
#include <vector>

namespace traverse::rec::detail {

namespace {

constexpr uint32_t kZstdMagic = 0xFD2FB528u;
constexpr uint32_t kSkippableMagicMask = 0xFFFFFFF0u;
constexpr uint32_t kSkippableMagicBase = 0x184D2A50u;
constexpr size_t kMaxBlockSize = size_t{128} * 1024u;
constexpr size_t kMaxWindowSize = size_t{64} * 1024u * 1024u;
constexpr uint32_t kMaxHuffBits = 11u;

uint64_t rotl64(uint64_t x, int r) noexcept {
    return (x << r) | (x >> (64 - r));
}

uint64_t xxh64_round(uint64_t acc, uint64_t input) noexcept {
    constexpr uint64_t kP1 = 0x9E3779B185EBCA87ULL;
    constexpr uint64_t kP2 = 0xC2B2AE3D27D4EB4FULL;
    acc += input * kP2;
    acc = rotl64(acc, 31);
    acc *= kP1;
    return acc;
}

uint64_t xxh64_merge_round(uint64_t acc, uint64_t val) noexcept {
    constexpr uint64_t kP1 = 0x9E3779B185EBCA87ULL;
    constexpr uint64_t kP4 = 0x85EBCA77C2B2AE63ULL;
    val = xxh64_round(0, val);
    acc ^= val;
    acc = acc * kP1 + kP4;
    return acc;
}

uint64_t xxh64_zero_seed(const uint8_t* data, size_t len) noexcept {
    constexpr uint64_t kP1 = 0x9E3779B185EBCA87ULL;
    constexpr uint64_t kP2 = 0xC2B2AE3D27D4EB4FULL;
    constexpr uint64_t kP3 = 0x165667B19E3779F9ULL;
    constexpr uint64_t kP4 = 0x85EBCA77C2B2AE63ULL;
    constexpr uint64_t kP5 = 0x27D4EB2F165667C5ULL;

    const uint8_t* p = data;
    const uint8_t* const end = data + len;
    uint64_t h = 0;

    if (len >= 32u) {
        const uint8_t* const limit = end - 32u;
        uint64_t v1 = kP1 + kP2;
        uint64_t v2 = kP2;
        uint64_t v3 = 0;
        uint64_t v4 = 0ULL - kP1;
        do {
            v1 = xxh64_round(v1, read_u64_le(p));
            v2 = xxh64_round(v2, read_u64_le(p + 8));
            v3 = xxh64_round(v3, read_u64_le(p + 16));
            v4 = xxh64_round(v4, read_u64_le(p + 24));
            p += 32;
        } while (p <= limit);
        h = rotl64(v1, 1) + rotl64(v2, 7) + rotl64(v3, 12) + rotl64(v4, 18);
        h = xxh64_merge_round(h, v1);
        h = xxh64_merge_round(h, v2);
        h = xxh64_merge_round(h, v3);
        h = xxh64_merge_round(h, v4);
    } else {
        h = kP5;
    }

    h += static_cast<uint64_t>(len);
    while (p + 8u <= end) {
        const uint64_t k1 = xxh64_round(0, read_u64_le(p));
        h ^= k1;
        h = rotl64(h, 27) * kP1 + kP4;
        p += 8;
    }
    if (p + 4u <= end) {
        h ^= static_cast<uint64_t>(read_u32_le(p)) * kP1;
        h = rotl64(h, 23) * kP2 + kP3;
        p += 4;
    }
    while (p < end) {
        h ^= static_cast<uint64_t>(*p++) * kP5;
        h = rotl64(h, 11) * kP1;
    }
    h ^= h >> 33;
    h *= kP2;
    h ^= h >> 29;
    h *= kP3;
    h ^= h >> 32;
    return h;
}

class ReverseBitReader {
public:
    bool init(const uint8_t* data, size_t len) noexcept {
        if (data == nullptr || len == 0u) {
            return false;
        }
        const uint8_t last = data[len - 1u];
        if (last == 0u) {
            return false;
        }
        int highest_bit = 7;
        while (highest_bit > 0 && ((last >> highest_bit) & 1u) == 0u) {
            --highest_bit;
        }
        data_ = data;
        bits_remaining_ = (len - 1u) * 8u + static_cast<size_t>(highest_bit);
        return true;
    }

    size_t bits_remaining() const noexcept { return bits_remaining_; }

    bool read_bits(uint32_t nbits, uint64_t& out) noexcept {
        if (nbits == 0u) {
            out = 0u;
            return true;
        }
        if (nbits > 56u || static_cast<size_t>(nbits) > bits_remaining_) {
            return false;
        }
        out = peek_bits_unchecked(nbits);
        bits_remaining_ -= nbits;
        return true;
    }

    uint32_t peek_bits_padded(uint32_t nbits) const noexcept {
        if (nbits == 0u) {
            return 0u;
        }
        const size_t avail = std::min<size_t>(bits_remaining_, nbits);
        uint32_t val = 0u;
        if (avail > 0u) {
            val = static_cast<uint32_t>(peek_bits_unchecked(static_cast<uint32_t>(avail)));
        }
        if (avail < nbits) {
            val <<= (nbits - static_cast<uint32_t>(avail));
        }
        return val;
    }

    bool consume(uint32_t nbits) noexcept {
        if (static_cast<size_t>(nbits) > bits_remaining_) {
            return false;
        }
        bits_remaining_ -= nbits;
        return true;
    }

private:
    uint64_t peek_bits_unchecked(uint32_t nbits) const noexcept {
        uint64_t val = 0u;
        size_t bit_pos = bits_remaining_;
        uint32_t left = nbits;
        while (left > 0u) {
            const size_t byte_idx = (bit_pos - 1u) / 8u;
            const uint32_t bits_in_byte = static_cast<uint32_t>((bit_pos - 1u) % 8u) + 1u;
            const uint32_t take = std::min(left, bits_in_byte);
            const uint32_t shift = bits_in_byte - take;
            const uint32_t chunk = (static_cast<uint32_t>(data_[byte_idx]) >> shift) & ((1u << take) - 1u);
            val = (val << take) | chunk;
            bit_pos -= take;
            left -= take;
        }
        return val;
    }

    const uint8_t* data_ = nullptr;
    size_t bits_remaining_ = 0u;
};

struct FseEntry {
    uint8_t symbol = 0u;
    uint8_t nb_bits = 0u;
    uint16_t baseline = 0u;
};

struct FseTable {
    bool valid = false;
    uint8_t accuracy_log = 0u;
    std::vector<FseEntry> entries;

    void set_rle(uint8_t symbol) {
        accuracy_log = 0u;
        entries.assign(1u, FseEntry{symbol, 0u, 0u});
        valid = true;
    }

    bool build_from_norm(const int16_t* norm, size_t max_symbol_count, uint8_t log) {
        if (log > 9u || max_symbol_count == 0u || max_symbol_count > 256u) {
            return false;
        }
        const uint32_t table_size = 1u << log;
        std::vector<uint8_t> table_symbols(table_size, 0u);
        std::array<uint16_t, 256> symbol_next{};

        int32_t sum = 0;
        uint32_t high_threshold = table_size - 1u;
        for (size_t s = 0; s < max_symbol_count; ++s) {
            if (norm[s] == -1) {
                table_symbols[high_threshold--] = static_cast<uint8_t>(s);
                symbol_next[s] = 1u;
                sum += 1;
            } else if (norm[s] > 0) {
                symbol_next[s] = static_cast<uint16_t>(norm[s]);
                sum += norm[s];
            } else if (norm[s] < -1) {
                return false;
            }
        }
        if (sum != static_cast<int32_t>(table_size)) {
            return false;
        }

        const uint32_t step = (table_size >> 1u) + (table_size >> 3u) + 3u;
        const uint32_t mask = table_size - 1u;
        uint32_t pos = 0u;
        for (size_t s = 0; s < max_symbol_count; ++s) {
            for (int i = 0; i < norm[s]; ++i) {
                table_symbols[pos] = static_cast<uint8_t>(s);
                do {
                    pos = (pos + step) & mask;
                } while (pos > high_threshold);
            }
        }
        if (pos != 0u) {
            return false;
        }

        entries.resize(table_size);
        for (uint32_t i = 0; i < table_size; ++i) {
            const uint8_t sym = table_symbols[i];
            const uint16_t next_state = symbol_next[sym]++;
            uint8_t nb_bits = 0u;
            uint32_t high_bit = next_state;
            while (high_bit > 1u) {
                high_bit >>= 1u;
                ++nb_bits;
            }
            const uint8_t bits_to_read = static_cast<uint8_t>(log - nb_bits);
            const uint16_t baseline = static_cast<uint16_t>((static_cast<uint32_t>(next_state) << bits_to_read) - table_size);
            entries[i] = FseEntry{sym, bits_to_read, baseline};
        }
        accuracy_log = log;
        valid = true;
        return true;
    }
};

bool read_fse_ncount(
    const uint8_t* src,
    size_t src_len,
    size_t max_symbols,
    uint8_t max_log,
    FseTable& out_table,
    size_t& out_consumed
) {
    if (src_len < 1u) {
        return false;
    }
    uint64_t bit_buf = 0u;
    int bit_count = 0;
    size_t pos = 0u;

    auto ensure_bits = [&](int need) noexcept {
        while (bit_count < need && pos < src_len) {
            bit_buf |= static_cast<uint64_t>(src[pos++]) << bit_count;
            bit_count += 8;
        }
    };

    ensure_bits(4);
    if (bit_count < 4) {
        return false;
    }
    const uint8_t accuracy_log = static_cast<uint8_t>((bit_buf & 0xFu) + 5u);
    if (accuracy_log > max_log) {
        return false;
    }
    bit_buf >>= 4;
    bit_count -= 4;

    int32_t remaining = (1 << accuracy_log) + 1;
    int32_t threshold = 1 << accuracy_log;
    int nb_bits = static_cast<int>(accuracy_log) + 1;

    std::array<int16_t, 256> norm{};
    size_t sym = 0u;
    bool prev_zero = false;

    while (remaining > 1 && sym < max_symbols) {
        if (prev_zero) {
            int repeat = 0;
            for (;;) {
                ensure_bits(2);
                if (bit_count < 2) {
                    return false;
                }
                const int r = static_cast<int>(bit_buf & 3u);
                bit_buf >>= 2;
                bit_count -= 2;
                repeat += r;
                if (r != 3) {
                    break;
                }
            }
            sym += static_cast<size_t>(repeat);
            if (sym >= max_symbols) {
                return false;
            }
        }

        const int32_t max_val = (2 * threshold - 1) - remaining;
        ensure_bits(nb_bits);
        if (bit_count < nb_bits - 1) {
            return false;
        }
        int32_t count_val = 0;
        const int32_t small_mask = threshold - 1;
        const int32_t small = static_cast<int32_t>(bit_buf & static_cast<uint64_t>(small_mask));
        if (small < max_val) {
            count_val = small;
            bit_buf >>= (nb_bits - 1);
            bit_count -= (nb_bits - 1);
        } else {
            if (bit_count < nb_bits) {
                return false;
            }
            count_val = static_cast<int32_t>(bit_buf & static_cast<uint64_t>((1 << nb_bits) - 1));
            if (count_val >= threshold) {
                count_val -= max_val;
            }
            bit_buf >>= nb_bits;
            bit_count -= nb_bits;
        }

        const int32_t prob = count_val - 1;
        norm[sym++] = static_cast<int16_t>(prob);
        if (prob == -1) {
            remaining -= 1;
        } else {
            remaining -= prob;
        }
        prev_zero = (prob == 0);
        if (remaining < 1) {
            return false;
        }
        while (remaining < threshold) {
            --nb_bits;
            threshold >>= 1;
        }
    }

    if (remaining != 1) {
        return false;
    }
    const size_t unused_bytes = static_cast<size_t>(bit_count / 8);
    out_consumed = pos - unused_bytes;
    return out_table.build_from_norm(norm.data(), sym, accuracy_log);
}

struct HuffEntry {
    uint8_t symbol = 0u;
    uint8_t nb_bits = 0u;
};

struct HuffTable {
    bool valid = false;
    uint8_t max_bits = 0u;
    std::vector<HuffEntry> entries;

    bool build_from_weights(const uint8_t* weights, size_t count) {
        if (count == 0u || count > 255u) {
            return false;
        }
        uint32_t weight_sum = 0u;
        for (size_t i = 0; i < count; ++i) {
            if (weights[i] > kMaxHuffBits) {
                return false;
            }
            if (weights[i] > 0u) {
                weight_sum += 1u << (weights[i] - 1u);
            }
        }
        if (weight_sum == 0u) {
            return false;
        }
        uint32_t max_b = 0u;
        uint32_t tmp = weight_sum;
        while (tmp > 0u) {
            tmp >>= 1u;
            ++max_b;
        }
        if (max_b == 0u || max_b > kMaxHuffBits) {
            return false;
        }
        const uint32_t total = 1u << max_b;
        const uint32_t left_over = total - weight_sum;
        if (left_over == 0u || (left_over & (left_over - 1u)) != 0u) {
            return false;
        }
        uint8_t last_weight = 1u;
        uint32_t lo = left_over;
        while (lo > 1u) {
            lo >>= 1u;
            ++last_weight;
        }

        std::array<uint8_t, 256> all_weights{};
        std::memcpy(all_weights.data(), weights, count);
        all_weights[count] = last_weight;
        const size_t total_syms = count + 1u;

        entries.assign(total, HuffEntry{});
        uint32_t code = 0u;
        for (uint32_t w = 1u; w <= max_b; ++w) {
            const uint8_t nb = static_cast<uint8_t>(max_b + 1u - w);
            const uint32_t span = 1u << (w - 1u);
            for (size_t s = 0; s < total_syms; ++s) {
                if (all_weights[s] == static_cast<uint8_t>(w)) {
                    if (code + span > total) {
                        return false;
                    }
                    for (uint32_t j = 0; j < span; ++j) {
                        entries[code + j] = HuffEntry{static_cast<uint8_t>(s), nb};
                    }
                    code += span;
                }
            }
        }
        if (code != total) {
            return false;
        }
        max_bits = static_cast<uint8_t>(max_b);
        valid = true;
        return true;
    }

    bool decode_stream(const uint8_t* src, size_t src_len, size_t expected_out, std::vector<uint8_t>& out) const {
        if (!valid) {
            return false;
        }
        ReverseBitReader br;
        if (!br.init(src, src_len)) {
            return false;
        }
        const size_t start_size = out.size();
        while (br.bits_remaining() > 0u) {
            if (out.size() - start_size >= expected_out) {
                return false;
            }
            const uint32_t idx = br.peek_bits_padded(max_bits);
            const HuffEntry& e = entries[idx];
            if (e.nb_bits == 0u || !br.consume(e.nb_bits)) {
                return false;
            }
            out.push_back(e.symbol);
        }
        return (out.size() - start_size) == expected_out;
    }
};

bool read_huffman_tree(const uint8_t* src, size_t src_len, HuffTable& out_huff, size_t& out_consumed) {
    if (src_len < 1u) {
        return false;
    }
    const uint8_t header = src[0];
    std::array<uint8_t, 256> weights{};
    size_t weight_count = 0u;

    if (header >= 128u) {
        weight_count = static_cast<size_t>(header) - 127u;
        const size_t bytes_needed = (weight_count + 1u) / 2u;
        if (1u + bytes_needed > src_len) {
            return false;
        }
        for (size_t i = 0; i < weight_count; ++i) {
            const uint8_t b = src[1u + (i / 2u)];
            weights[i] = (i % 2u == 0u) ? static_cast<uint8_t>(b >> 4u) : static_cast<uint8_t>(b & 0xFu);
        }
        out_consumed = 1u + bytes_needed;
    } else {
        const size_t compressed_size = static_cast<size_t>(header);
        if (compressed_size == 0u || 1u + compressed_size > src_len) {
            return false;
        }
        FseTable fse;
        size_t fse_hdr_len = 0u;
        if (!read_fse_ncount(src + 1u, compressed_size, 13u, 6u, fse, fse_hdr_len) ||
            fse_hdr_len >= compressed_size) {
            return false;
        }
        ReverseBitReader br;
        if (!br.init(src + 1u + fse_hdr_len, compressed_size - fse_hdr_len)) {
            return false;
        }
        uint64_t s1 = 0u;
        uint64_t s2 = 0u;
        if (!br.read_bits(fse.accuracy_log, s1) || !br.read_bits(fse.accuracy_log, s2)) {
            return false;
        }
        for (;;) {
            if (weight_count >= 255u) {
                return false;
            }
            const FseEntry& e1 = fse.entries[static_cast<size_t>(s1)];
            weights[weight_count++] = e1.symbol;
            uint64_t extra = 0u;
            if (!br.read_bits(e1.nb_bits, extra)) {
                if (weight_count >= 255u) {
                    return false;
                }
                weights[weight_count++] = fse.entries[static_cast<size_t>(s2)].symbol;
                break;
            }
            s1 = static_cast<uint64_t>(e1.baseline) + extra;

            if (weight_count >= 255u) {
                return false;
            }
            const FseEntry& e2 = fse.entries[static_cast<size_t>(s2)];
            weights[weight_count++] = e2.symbol;
            if (!br.read_bits(e2.nb_bits, extra)) {
                if (weight_count >= 255u) {
                    return false;
                }
                weights[weight_count++] = fse.entries[static_cast<size_t>(s1)].symbol;
                break;
            }
            s2 = static_cast<uint64_t>(e2.baseline) + extra;
        }
        out_consumed = 1u + compressed_size;
    }

    return out_huff.build_from_weights(weights.data(), weight_count);
}

constexpr int16_t kPredefLL[36] = {
    4, 3, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 1, 1, 1, 2, 2,
    2, 2, 2, 2, 2, 2, 2, 3, 2, 1, 1, 1, 1, 1, -1, -1, -1, -1
};
constexpr int16_t kPredefML[53] = {
    1, 4, 3, 2, 2, 2, 2, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1, -1, -1, -1, -1, -1, -1, -1
};
constexpr int16_t kPredefOF[29] = {
    1, 1, 1, 1, 1, 1, 2, 2, 2, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, -1, -1, -1, -1, -1
};

constexpr uint32_t kLLBase[36] = {
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15,
    16, 18, 20, 22, 24, 28, 32, 40, 48, 64, 128, 256, 512, 1024, 2048, 4096,
    8192, 16384, 32768, 65536
};
constexpr uint8_t kLLBits[36] = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    1, 1, 1, 1, 2, 2, 3, 3, 4, 6, 7, 8, 9, 10, 11, 12,
    13, 14, 15, 16
};
constexpr uint32_t kMLBase[53] = {
    3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18,
    19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 34,
    35, 37, 39, 41, 43, 47, 51, 59, 67, 83, 99, 131, 259, 515, 1027, 2051,
    4099, 8195, 16387, 32771, 65539
};
constexpr uint8_t kMLBits[53] = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    1, 1, 1, 1, 2, 2, 3, 3, 4, 4, 5, 7, 8, 9, 10, 11,
    12, 13, 14, 15, 16
};

struct FrameDecoderState {
    HuffTable huff;
    FseTable ll_table;
    FseTable of_table;
    FseTable ml_table;
    uint64_t rep[3] = {1u, 4u, 8u};
};

bool load_seq_table(
    uint8_t mode,
    const uint8_t*& p,
    const uint8_t* end,
    const int16_t* predef,
    size_t predef_count,
    uint8_t predef_log,
    size_t max_symbols,
    uint8_t max_log,
    FseTable& table
) {
    if (mode == 0u) {
        return table.build_from_norm(predef, predef_count, predef_log);
    }
    if (mode == 1u) {
        if (p >= end) {
            return false;
        }
        const uint8_t sym = *p++;
        if (sym >= max_symbols) {
            return false;
        }
        table.set_rle(sym);
        return true;
    }
    if (mode == 2u) {
        size_t consumed = 0u;
        if (!read_fse_ncount(p, static_cast<size_t>(end - p), max_symbols, max_log, table, consumed)) {
            return false;
        }
        p += consumed;
        return true;
    }
    return table.valid;
}

bool decode_compressed_block(
    const uint8_t* block,
    size_t block_len,
    size_t frame_start,
    size_t window_size,
    size_t max_out_bytes,
    FrameDecoderState& state,
    std::vector<uint8_t>& out
) {
    if (block_len < 1u) {
        return false;
    }
    const uint8_t* p = block;
    const uint8_t* const end = block + block_len;

    const uint8_t lit_hdr0 = p[0];
    const uint8_t lit_type = lit_hdr0 & 3u;
    const uint8_t size_fmt = (lit_hdr0 >> 2u) & 3u;
    std::vector<uint8_t> literals;

    if (lit_type == 0u || lit_type == 1u) {
        size_t regen_size = 0u;
        if (size_fmt == 0u || size_fmt == 2u) {
            regen_size = lit_hdr0 >> 3u;
            p += 1u;
        } else if (size_fmt == 1u) {
            if (static_cast<size_t>(end - p) < 2u) return false;
            regen_size = (static_cast<size_t>(p[0]) >> 4u) | (static_cast<size_t>(p[1]) << 4u);
            p += 2u;
        } else {
            if (static_cast<size_t>(end - p) < 3u) return false;
            regen_size = (static_cast<size_t>(p[0]) >> 4u) |
                         (static_cast<size_t>(p[1]) << 4u) |
                         (static_cast<size_t>(p[2]) << 12u);
            p += 3u;
        }
        if (regen_size > kMaxBlockSize) {
            return false;
        }
        if (lit_type == 0u) {
            if (static_cast<size_t>(end - p) < regen_size) return false;
            literals.assign(p, p + regen_size);
            p += regen_size;
        } else {
            if (p >= end) return false;
            literals.assign(regen_size, *p++);
        }
    } else {
        size_t regen_size = 0u;
        size_t comp_size = 0u;
        const bool four_streams = (size_fmt != 0u);
        if (size_fmt == 0u || size_fmt == 1u) {
            if (static_cast<size_t>(end - p) < 3u) return false;
            const uint32_t v = static_cast<uint32_t>(p[0]) |
                               (static_cast<uint32_t>(p[1]) << 8u) |
                               (static_cast<uint32_t>(p[2]) << 16u);
            regen_size = (v >> 4u) & 0x3FFu;
            comp_size = (v >> 14u) & 0x3FFu;
            p += 3u;
        } else if (size_fmt == 2u) {
            if (static_cast<size_t>(end - p) < 4u) return false;
            const uint32_t v = read_u32_le(p);
            regen_size = (v >> 4u) & 0x3FFFu;
            comp_size = (v >> 18u) & 0x3FFFu;
            p += 4u;
        } else {
            if (static_cast<size_t>(end - p) < 5u) return false;
            const uint64_t v = static_cast<uint64_t>(read_u32_le(p)) |
                               (static_cast<uint64_t>(p[4]) << 32u);
            regen_size = static_cast<size_t>((v >> 4u) & 0x3FFFFu);
            comp_size = static_cast<size_t>((v >> 22u) & 0x3FFFFu);
            p += 5u;
        }
        if (regen_size > kMaxBlockSize || static_cast<size_t>(end - p) < comp_size) {
            return false;
        }
        const uint8_t* const lit_stream_end = p + comp_size;
        if (lit_type == 2u) {
            size_t tree_bytes = 0u;
            if (!read_huffman_tree(p, comp_size, state.huff, tree_bytes)) {
                return false;
            }
            p += tree_bytes;
        } else if (!state.huff.valid) {
            return false;
        }

        literals.reserve(regen_size);
        const size_t stream_bytes = static_cast<size_t>(lit_stream_end - p);
        if (!four_streams) {
            if (!state.huff.decode_stream(p, stream_bytes, regen_size, literals)) {
                return false;
            }
        } else {
            if (stream_bytes < 6u) {
                return false;
            }
            const size_t s0 = read_u16_le(p);
            const size_t s1 = read_u16_le(p + 2u);
            const size_t s2 = read_u16_le(p + 4u);
            if (6u + s0 + s1 + s2 > stream_bytes) {
                return false;
            }
            const size_t s3 = stream_bytes - 6u - s0 - s1 - s2;
            const size_t chunk = (regen_size + 3u) / 4u;
            if (chunk * 3u > regen_size) {
                return false;
            }
            const size_t last_chunk = regen_size - chunk * 3u;
            const uint8_t* sp = p + 6u;
            if (!state.huff.decode_stream(sp, s0, chunk, literals)) return false;
            sp += s0;
            if (!state.huff.decode_stream(sp, s1, chunk, literals)) return false;
            sp += s1;
            if (!state.huff.decode_stream(sp, s2, chunk, literals)) return false;
            sp += s2;
            if (!state.huff.decode_stream(sp, s3, last_chunk, literals)) return false;
        }
        p = lit_stream_end;
    }

    if (p >= end) {
        return false;
    }
    const size_t block_out_start = out.size();
    const size_t max_block_out = std::min(kMaxBlockSize, window_size);

    size_t num_sequences = 0u;
    const uint8_t b0 = *p++;
    if (b0 == 0u) {
        if (p != end) return false;
        if (literals.size() > max_block_out || literals.size() > max_out_bytes - out.size()) {
            return false;
        }
        out.insert(out.end(), literals.begin(), literals.end());
        return true;
    } else if (b0 < 128u) {
        num_sequences = b0;
    } else if (b0 < 255u) {
        if (p >= end) return false;
        num_sequences = (static_cast<size_t>(b0 - 128u) << 8u) + static_cast<size_t>(*p++);
    } else {
        if (static_cast<size_t>(end - p) < 2u) return false;
        num_sequences = static_cast<size_t>(read_u16_le(p)) + 0x7F00u;
        p += 2u;
    }

    if (p >= end) {
        return false;
    }
    const uint8_t modes = *p++;
    if ((modes & 3u) != 0u) {
        return false;
    }
    const uint8_t ll_mode = (modes >> 6u) & 3u;
    const uint8_t of_mode = (modes >> 4u) & 3u;
    const uint8_t ml_mode = (modes >> 2u) & 3u;

    if (!load_seq_table(ll_mode, p, end, kPredefLL, 36u, 6u, 36u, 9u, state.ll_table) ||
        !load_seq_table(of_mode, p, end, kPredefOF, 29u, 5u, 32u, 8u, state.of_table) ||
        !load_seq_table(ml_mode, p, end, kPredefML, 53u, 6u, 53u, 9u, state.ml_table)) {
        return false;
    }

    ReverseBitReader br;
    if (!br.init(p, static_cast<size_t>(end - p))) {
        return false;
    }
    uint64_t ll_state = 0u;
    uint64_t of_state = 0u;
    uint64_t ml_state = 0u;
    if (!br.read_bits(state.ll_table.accuracy_log, ll_state) ||
        !br.read_bits(state.of_table.accuracy_log, of_state) ||
        !br.read_bits(state.ml_table.accuracy_log, ml_state)) {
        return false;
    }

    size_t lit_pos = 0u;
    for (size_t i = 0; i < num_sequences; ++i) {
        const FseEntry& ll_e = state.ll_table.entries[static_cast<size_t>(ll_state)];
        const FseEntry& of_e = state.of_table.entries[static_cast<size_t>(of_state)];
        const FseEntry& ml_e = state.ml_table.entries[static_cast<size_t>(ml_state)];
        if (ll_e.symbol >= 36u || of_e.symbol >= 32u || ml_e.symbol >= 53u) {
            return false;
        }

        uint64_t of_extra = 0u;
        uint64_t ml_extra = 0u;
        uint64_t ll_extra = 0u;
        if (!br.read_bits(of_e.symbol, of_extra) ||
            !br.read_bits(kMLBits[ml_e.symbol], ml_extra) ||
            !br.read_bits(kLLBits[ll_e.symbol], ll_extra)) {
            return false;
        }

        const uint64_t of_val = (1ULL << of_e.symbol) + of_extra;
        const size_t ml_val = static_cast<size_t>(kMLBase[ml_e.symbol] + ml_extra);
        const size_t ll_val = static_cast<size_t>(kLLBase[ll_e.symbol] + ll_extra);

        if (i + 1u < num_sequences) {
            uint64_t next_ll = 0u;
            uint64_t next_ml = 0u;
            uint64_t next_of = 0u;
            if (!br.read_bits(ll_e.nb_bits, next_ll) ||
                !br.read_bits(ml_e.nb_bits, next_ml) ||
                !br.read_bits(of_e.nb_bits, next_of)) {
                return false;
            }
            ll_state = static_cast<uint64_t>(ll_e.baseline) + next_ll;
            ml_state = static_cast<uint64_t>(ml_e.baseline) + next_ml;
            of_state = static_cast<uint64_t>(of_e.baseline) + next_of;
        }

        uint64_t offset = 0u;
        if (of_val > 3u) {
            offset = of_val - 3u;
            state.rep[2] = state.rep[1];
            state.rep[1] = state.rep[0];
            state.rep[0] = offset;
        } else {
            const uint64_t idx = (of_val - 1u) + (ll_val == 0u ? 1u : 0u);
            if (idx == 3u) {
                if (state.rep[0] <= 1u) {
                    return false;
                }
                offset = state.rep[0] - 1u;
            } else {
                offset = state.rep[idx];
            }
            if (idx == 1u) {
                std::swap(state.rep[0], state.rep[1]);
            } else if (idx >= 2u) {
                state.rep[2] = state.rep[1];
                state.rep[1] = state.rep[0];
                state.rep[0] = offset;
            }
        }

        if (ll_val > literals.size() - lit_pos) {
            return false;
        }
        if (ll_val > max_out_bytes - out.size() || ml_val > max_out_bytes - out.size() - ll_val) {
            return false;
        }
        if (out.size() - block_out_start + ll_val + ml_val > max_block_out) {
            return false;
        }
        out.insert(out.end(), literals.begin() + static_cast<std::ptrdiff_t>(lit_pos),
                   literals.begin() + static_cast<std::ptrdiff_t>(lit_pos + ll_val));
        lit_pos += ll_val;

        const size_t frame_decoded = out.size() - frame_start;
        if (offset == 0u || offset > frame_decoded || offset > window_size) {
            return false;
        }
        const size_t match_start = out.size() - static_cast<size_t>(offset);
        for (size_t m = 0; m < ml_val; ++m) {
            out.push_back(out[match_start + m]);
        }
    }

    if (br.bits_remaining() != 0u) {
        return false;
    }

    const size_t tail_lits = literals.size() - lit_pos;
    if (tail_lits > max_out_bytes - out.size() ||
        out.size() - block_out_start + tail_lits > max_block_out) {
        return false;
    }
    out.insert(out.end(), literals.begin() + static_cast<std::ptrdiff_t>(lit_pos), literals.end());
    return true;
}

} // namespace

} // namespace traverse::rec::detail

extern "C" {

TV_REC_API tv_rec_status_t tv_rec_zstd_decompress(
    const uint8_t* src,
    size_t src_len,
    size_t max_out_bytes,
    tv_rec_buffer_t* out_buf
) {
    if (out_buf == nullptr) {
        return TV_REC_ERR_INVALID_ARG;
    }
    out_buf->data = nullptr;
    out_buf->len = 0u;
    if (src == nullptr || src_len < 4u || max_out_bytes == 0u ||
        max_out_bytes > traverse::rec::detail::kMaxWindowSize) {
        return TV_REC_ERR_INVALID_ARG;
    }

    try {
        std::vector<uint8_t> out;
        size_t pos = 0u;
        bool decoded_any_frame = false;

        while (pos < src_len) {
            if (src_len - pos < 4u) {
                return TV_REC_ERR_CORRUPT_DATA;
            }
            const uint32_t magic = traverse::rec::detail::read_u32_le(src + pos);
            pos += 4u;

            if ((magic & traverse::rec::detail::kSkippableMagicMask) ==
                traverse::rec::detail::kSkippableMagicBase) {
                if (src_len - pos < 4u) {
                    return TV_REC_ERR_CORRUPT_DATA;
                }
                const uint32_t skip_len = traverse::rec::detail::read_u32_le(src + pos);
                pos += 4u;
                if (skip_len > src_len - pos) {
                    return TV_REC_ERR_CORRUPT_DATA;
                }
                pos += skip_len;
                continue;
            }

            if (magic != traverse::rec::detail::kZstdMagic) {
                return TV_REC_ERR_CORRUPT_DATA;
            }
            if (pos >= src_len) {
                return TV_REC_ERR_CORRUPT_DATA;
            }

            const uint8_t fhd = src[pos++];
            const uint8_t fcs_flag = (fhd >> 6u) & 3u;
            const bool single_segment = ((fhd >> 5u) & 1u) != 0u;
            if (((fhd >> 3u) & 1u) != 0u) {
                return TV_REC_ERR_CORRUPT_DATA;
            }
            const bool checksum_flag = ((fhd >> 2u) & 1u) != 0u;
            const uint8_t dict_id_flag = fhd & 3u;

            uint64_t window_size = 0u;
            if (!single_segment) {
                if (pos >= src_len) return TV_REC_ERR_CORRUPT_DATA;
                const uint8_t wd = src[pos++];
                const uint8_t exp = wd >> 3u;
                const uint8_t mant = wd & 7u;
                if (exp > 20u) {
                    return TV_REC_ERR_CORRUPT_DATA;
                }
                const uint64_t base = 1ULL << (10u + exp);
                window_size = base + (base >> 3u) * mant;
            }

            const size_t dict_id_bytes = (dict_id_flag == 3u) ? 4u : dict_id_flag;
            if (dict_id_bytes > src_len - pos) {
                return TV_REC_ERR_CORRUPT_DATA;
            }
            uint32_t dict_id = 0u;
            for (size_t i = 0; i < dict_id_bytes; ++i) {
                dict_id |= static_cast<uint32_t>(src[pos++]) << (i * 8u);
            }
            if (dict_id != 0u) {
                return TV_REC_ERR_UNSUPPORTED_VERSION;
            }

            bool has_fcs = false;
            uint64_t fcs = 0u;
            if (fcs_flag == 0u) {
                if (single_segment) {
                    if (pos >= src_len) return TV_REC_ERR_CORRUPT_DATA;
                    fcs = src[pos++];
                    has_fcs = true;
                }
            } else if (fcs_flag == 1u) {
                if (src_len - pos < 2u) return TV_REC_ERR_CORRUPT_DATA;
                fcs = static_cast<uint64_t>(traverse::rec::detail::read_u16_le(src + pos)) + 256u;
                pos += 2u;
                has_fcs = true;
            } else if (fcs_flag == 2u) {
                if (src_len - pos < 4u) return TV_REC_ERR_CORRUPT_DATA;
                fcs = traverse::rec::detail::read_u32_le(src + pos);
                pos += 4u;
                has_fcs = true;
            } else {
                if (src_len - pos < 8u) return TV_REC_ERR_CORRUPT_DATA;
                fcs = traverse::rec::detail::read_u64_le(src + pos);
                pos += 8u;
                has_fcs = true;
            }

            if (single_segment) {
                window_size = fcs;
            }
            if (window_size > traverse::rec::detail::kMaxWindowSize) {
                return TV_REC_ERR_CORRUPT_DATA;
            }
            if (has_fcs && fcs > max_out_bytes - out.size()) {
                return TV_REC_ERR_CORRUPT_DATA;
            }
            if (has_fcs) {
                out.reserve(out.size() + static_cast<size_t>(fcs));
            }

            const size_t frame_start = out.size();
            traverse::rec::detail::FrameDecoderState state{};
            bool last_block = false;
            while (!last_block) {
                if (src_len - pos < 3u) {
                    return TV_REC_ERR_CORRUPT_DATA;
                }
                const uint32_t bh = static_cast<uint32_t>(src[pos]) |
                                    (static_cast<uint32_t>(src[pos + 1u]) << 8u) |
                                    (static_cast<uint32_t>(src[pos + 2u]) << 16u);
                pos += 3u;
                last_block = (bh & 1u) != 0u;
                const uint32_t btype = (bh >> 1u) & 3u;
                const size_t bsize = static_cast<size_t>(bh >> 3u);

                if (btype == 0u) {
                    if (bsize > traverse::rec::detail::kMaxBlockSize ||
                        bsize > src_len - pos ||
                        bsize > max_out_bytes - out.size()) {
                        return TV_REC_ERR_CORRUPT_DATA;
                    }
                    out.insert(out.end(), src + pos, src + pos + bsize);
                    pos += bsize;
                } else if (btype == 1u) {
                    if (pos >= src_len ||
                        bsize > traverse::rec::detail::kMaxBlockSize ||
                        bsize > max_out_bytes - out.size()) {
                        return TV_REC_ERR_CORRUPT_DATA;
                    }
                    out.insert(out.end(), bsize, src[pos++]);
                } else if (btype == 2u) {
                    if (bsize > src_len - pos) {
                        return TV_REC_ERR_CORRUPT_DATA;
                    }
                    if (!traverse::rec::detail::decode_compressed_block(
                            src + pos,
                            bsize,
                            frame_start,
                            static_cast<size_t>(std::max<uint64_t>(window_size, 1u)),
                            max_out_bytes,
                            state,
                            out)) {
                        return TV_REC_ERR_CORRUPT_DATA;
                    }
                    pos += bsize;
                } else {
                    return TV_REC_ERR_CORRUPT_DATA;
                }
            }

            if (has_fcs && (out.size() - frame_start) != fcs) {
                return TV_REC_ERR_CORRUPT_DATA;
            }
            if (checksum_flag) {
                if (src_len - pos < 4u) {
                    return TV_REC_ERR_CORRUPT_DATA;
                }
                const uint32_t expected_chk = traverse::rec::detail::read_u32_le(src + pos);
                pos += 4u;
                const uint64_t actual_hash = traverse::rec::detail::xxh64_zero_seed(
                    out.data() + frame_start, out.size() - frame_start);
                if (static_cast<uint32_t>(actual_hash & 0xFFFFFFFFu) != expected_chk) {
                    return TV_REC_ERR_CORRUPT_DATA;
                }
            }
            decoded_any_frame = true;
        }

        if (!decoded_any_frame) {
            return TV_REC_ERR_CORRUPT_DATA;
        }

        if (out.empty()) {
            return TV_REC_OK;
        }
        const tv_rec_status_t alloc_st = tv_rec_buffer_alloc(out.size(), out_buf);
        if (alloc_st != TV_REC_OK) {
            return alloc_st;
        }
        std::memcpy(out_buf->data, out.data(), out.size());
        return TV_REC_OK;
    } catch (const std::bad_alloc&) {
        return TV_REC_ERR_OUT_OF_MEMORY;
    } catch (...) {
        return TV_REC_ERR_CORRUPT_DATA;
    }
}

} // extern "C"
