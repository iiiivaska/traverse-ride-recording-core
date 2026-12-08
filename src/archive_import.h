#ifndef TV_REC_ARCHIVE_IMPORT_H
#define TV_REC_ARCHIVE_IMPORT_H

#include "tv_rec_mobile.h"

namespace traverse::rec::detail {

struct ImportContext {
    tv_rec_track_words_fn emit;
    void* ctx;
    size_t tracks = 0;
    size_t points = 0;
    uint64_t expanded_bytes = 0;
};

tv_rec_status_t import_archive_entry(const tv_rec_zip_entry_info_t* info, const uint8_t* bytes,
                                     size_t length, void* context);

} // namespace traverse::rec::detail
#endif
