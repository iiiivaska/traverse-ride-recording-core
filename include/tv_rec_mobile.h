#ifndef TV_REC_MOBILE_H
#define TV_REC_MOBILE_H
#include "tv_rec_core.h"

#ifdef __cplusplus
extern "C" {
#endif

#define TV_REC_MOBILE_POINT_LIMIT 250000u
#define TV_REC_MOBILE_TRACK_LIMIT 1024u
/* Eight 64-bit words per point: timestamp, IEEE lat/lon, IEEE float altitude/accuracy/speed,
 * segment index and flags. Float bits and uint32 fields occupy the low 32 bits. */
#define TV_REC_FIX_WORDS 8u

/* confirmed_descent=1 restores motorized-class edges only after explicit user confirmation. */
TV_REC_API tv_rec_status_t tv_rec_track_words_to_cells(const int64_t* words, size_t word_count,
    int resolution, int confirmed_descent, uint64_t** cells, size_t* count);

typedef tv_rec_status_t (*tv_rec_track_words_fn)(int format, const int64_t* words, size_t word_count, void* ctx);
/* Format UNKNOWN selects a ZIP archive. Callback storage is valid only during the call.
 * Consumers must discard previous callbacks when the aggregate result is an error. */
TV_REC_API tv_rec_status_t tv_rec_import_track_words_fd(int fd, int format, tv_rec_track_words_fn emit, void* ctx);
#ifdef __cplusplus
}
#endif
#endif
