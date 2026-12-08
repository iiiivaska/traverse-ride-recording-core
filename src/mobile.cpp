#include "archive_import.h"
#include "rec_internal.h"
#include <algorithm>
#include <bit>
#include <memory>
#include <string_view>
#include <vector>

namespace {
using traverse::rec::detail::ImportContext;

struct ParsedTrack {
    tv_rec_parsed_track_t value{};
    ~ParsedTrack() { tv_rec_parsed_track_free(&value); }
};

tv_rec_status_t emit_track(const tv_rec_parsed_track_t& track, ImportContext& context) {
    if (context.tracks >= TV_REC_MOBILE_TRACK_LIMIT ||
        track.point_count > TV_REC_MOBILE_POINT_LIMIT - context.points) return TV_REC_ERR_CORRUPT_DATA;
    std::vector<int64_t> words;
    words.reserve(track.point_count * TV_REC_FIX_WORDS);
    for (size_t i = 0; i < track.point_count; ++i) {
        const auto& p = track.points[i];
        words.insert(words.end(), {p.timestamp_ms, std::bit_cast<int64_t>(p.lat_deg),
            std::bit_cast<int64_t>(p.lon_deg), std::bit_cast<uint32_t>(p.altitude_m),
            std::bit_cast<uint32_t>(p.horizontal_accuracy_m), std::bit_cast<uint32_t>(p.speed_mps),
            p.segment_index, p.flags});
    }
    context.points += track.point_count;
    ++context.tracks;
    return context.emit(track.format, words.data(), words.size(), context.ctx);
}

bool ends_with_extension(std::string_view path, std::string_view suffix) {
    if (path.size() < suffix.size()) return false;
    const auto tail = path.substr(path.size() - suffix.size());
    return std::equal(tail.begin(), tail.end(), suffix.begin(), [](char a, char b) {
        return (a >= 'A' && a <= 'Z' ? a + ('a' - 'A') : a) == b;
    });
}

} // namespace

tv_rec_status_t traverse::rec::detail::import_archive_entry(const tv_rec_zip_entry_info_t* info, const uint8_t* bytes,
                              size_t length, void* raw) {
    auto& context = *static_cast<ImportContext*>(raw);
    const auto remaining = TV_REC_ZIP_MAX_TOTAL_BYTES - context.expanded_bytes;
    if (length > remaining) return TV_REC_ERR_CORRUPT_DATA;
    context.expanded_bytes += length;

    std::string_view path(info->path);
    const bool gzip = ends_with_extension(path, ".gz");
    if (gzip) path.remove_suffix(3);
    const auto parser = ends_with_extension(path, ".gpx") ? tv_rec_parse_gpx_bytes :
                        ends_with_extension(path, ".tcx") ? tv_rec_parse_tcx_bytes :
                        ends_with_extension(path, ".fit") ? tv_rec_parse_fit_bytes : nullptr;
    if (!parser) return TV_REC_OK;
    std::vector<uint8_t> expanded;
    if (gzip) {
        const auto retained = length + (info->compression_method == 0 ? 0 : info->compressed_size);
        if (retained >= TV_REC_PARSER_MAX_FILE_BYTES) return TV_REC_ERR_CORRUPT_DATA;
        const auto limit = std::min<uint64_t>({remaining, TV_REC_PARSER_MAX_FILE_BYTES - retained,
            TV_REC_ZIP_MAX_COMPRESSION_RATIO * std::min<uint64_t>(length, info->compressed_size)});
        const auto status = traverse::rec::detail::inflate_gzip(bytes, length, limit, expanded);
        if (status != TV_REC_OK) return status;
        if (expanded.size() > length) context.expanded_bytes += expanded.size() - length;
        bytes = expanded.data();
        length = expanded.size();
    }
    ParsedTrack track;
    const auto status = parser(bytes, length, &track.value);
    return status == TV_REC_OK ? emit_track(track.value, context) : status;
}

tv_rec_status_t tv_rec_import_track_words_fd(int fd, int format, tv_rec_track_words_fn emit, void* ctx) {
    if (fd < 0 || !emit) return TV_REC_ERR_INVALID_ARG;
    ImportContext context{emit, ctx};
    try {
        if (format == TV_REC_FMT_UNKNOWN) return tv_rec_stream_zip_fd(fd, traverse::rec::detail::import_archive_entry, &context);
        const auto parser = format == TV_REC_FMT_GPX ? tv_rec_parse_gpx_fd : format == TV_REC_FMT_TCX ?
                            tv_rec_parse_tcx_fd : format == TV_REC_FMT_FIT ? tv_rec_parse_fit_fd : nullptr;
        if (!parser) return TV_REC_ERR_INVALID_ARG;
        ParsedTrack track;
        const auto status = parser(fd, &track.value);
        return status == TV_REC_OK ? emit_track(track.value, context) : status;
    } catch (const std::bad_alloc&) {
        return TV_REC_ERR_OUT_OF_MEMORY;
    }
}

tv_rec_status_t tv_rec_track_words_to_cells(const int64_t* words, size_t n, int res, int confirmed_descent,
                                            uint64_t** cells, size_t* count) {
    if (!cells || !count || res < 0 || res > 15 || (n && !words) ||
        n % TV_REC_FIX_WORDS || n / TV_REC_FIX_WORDS > TV_REC_MOBILE_POINT_LIMIT)
        return TV_REC_ERR_INVALID_ARG;
    *cells = nullptr;
    *count = 0;
    if (!n) return TV_REC_OK;
    try {
        std::vector<tv_rec_gps_fix_t> fixes;
        fixes.reserve(n / TV_REC_FIX_WORDS);
        for (size_t i = 0; i < n; i += TV_REC_FIX_WORDS) {
            const auto* p = words + i;
            fixes.push_back({p[0], std::bit_cast<double>(p[1]), std::bit_cast<double>(p[2]),
                std::bit_cast<float>(static_cast<uint32_t>(p[3])), std::bit_cast<float>(static_cast<uint32_t>(p[4])),
                std::bit_cast<float>(static_cast<uint32_t>(p[5])), static_cast<uint32_t>(p[6]), static_cast<uint32_t>(p[7])});
        }
        return traverse::rec::detail::classified_track_cells(
            fixes.data(), fixes.size(), res, confirmed_descent == 1, nullptr, nullptr, cells, count);
    } catch (const std::bad_alloc&) {
        return TV_REC_ERR_OUT_OF_MEMORY;
    }
}
