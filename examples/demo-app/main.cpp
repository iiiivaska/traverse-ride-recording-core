#include "tv_rec_core.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <string>
#include <unistd.h>
#include <vector>

namespace {

constexpr double kMetersPerDegLat = 111195.0;

struct DemoDem {
    double origin_lat;
    double split_lat;
};

int demo_dem_elevation(double lat, double /*lon*/, void* ctx, double* out_elev) {
    const auto* dem = static_cast<const DemoDem*>(ctx);
    if (lat <= dem->split_lat) {
        // -6% paved downhill
        const double d = (lat - dem->origin_lat) * kMetersPerDegLat;
        *out_elev = 260.0 - d * 0.06;
    } else {
        // +1% flat/uphill tail
        const double base = 260.0 - (dem->split_lat - dem->origin_lat) * kMetersPerDegLat * 0.06;
        const double d = (lat - dem->split_lat) * kMetersPerDegLat;
        *out_elev = base + d * 0.01;
    }
    return 1;
}

} // namespace

int main(int argc, char** argv) {
    if (tv_rec_abi_version() != TV_REC_CORE_ABI_VERSION || tv_rec_h3_pin_major() != 4u) {
        std::fprintf(stderr, "ABI or H3 pin mismatch\n");
        return EXIT_FAILURE;
    }

    // 1. Optional GPX fixture parse via POSIX fd (TOCTOU-safe)
    size_t fixture_pts = 0u;
    if (argc > 1) {
        const int fd = ::open(argv[1], O_RDONLY);
        if (fd < 0) {
            std::fprintf(stderr, "Failed to open synthetic fixture: %s\n", argv[1]);
            return EXIT_FAILURE;
        }
        tv_rec_parsed_track_t gpx{};
        const tv_rec_status_t pst = tv_rec_parse_gpx_fd(fd, &gpx);
        ::close(fd);
        if (pst != TV_REC_OK || gpx.point_count == 0u) {
            std::fprintf(stderr, "Failed to parse GPX fixture (status=%d)\n", static_cast<int>(pst));
            tv_rec_parsed_track_free(&gpx);
            return EXIT_FAILURE;
        }
        fixture_pts = gpx.point_count;
        tv_rec_parsed_track_free(&gpx);
    }

    // 2. Write synthetic Berlin Tiergarten 1Hz track to durable fsync WAL:
    //    - 20s fast descent (58 km/h on -6% slope -> CLEAN)
    //    - 90s OEM-kill gap -> clean segment break without straight chord
    //    - 30s motorized tail (58 km/h on +1% climb -> SUSPECTED_MOTORIZED)
    char tmpl[] = "/tmp/tv_rec_demo_XXXXXX";
    const int tmp_fd = ::mkstemp(tmpl);
    if (tmp_fd >= 0) {
        ::close(tmp_fd);
        ::unlink(tmpl);
    }
    const std::string wal_path = std::string(tmpl) + ".wal";

    tv_rec_wal_t* wal = nullptr;
    if (tv_rec_wal_open(wal_path.c_str(), &wal) != TV_REC_OK) {
        std::fprintf(stderr, "WAL open failed\n");
        return EXIT_FAILURE;
    }

    const double origin_lat = 52.5020;
    const double lon = 13.3550;
    const double speed_mps = 58.0 / 3.6;
    const double dlat_s = speed_mps / kMetersPerDegLat;
    int64_t ts = 1767254400000LL;
    double cur_lat = origin_lat;

    // Fast descent leg (21 fixes)
    for (int s = 0; s <= 20; ++s) {
        tv_rec_gps_fix_t fix{};
        fix.timestamp_ms = ts;
        fix.lat_deg = cur_lat;
        fix.lon_deg = lon;
        fix.altitude_m = 200.0f;
        fix.horizontal_accuracy_m = 4.0f;
        fix.speed_mps = static_cast<float>(speed_mps);
        if (tv_rec_wal_append_fix(wal, &fix) != TV_REC_OK) {
            std::fprintf(stderr, "WAL append failed\n");
            tv_rec_wal_close(wal);
            ::unlink(wal_path.c_str());
            return EXIT_FAILURE;
        }
        ts += 1000LL;
        cur_lat += dlat_s;
    }
    const double split_lat = cur_lat;

    // Simulate 90-second OEM-kill downtime gap
    ts += 90000LL;

    // Motorized flat/uphill tail leg (31 fixes)
    for (int s = 0; s <= 30; ++s) {
        tv_rec_gps_fix_t fix{};
        fix.timestamp_ms = ts;
        fix.lat_deg = cur_lat;
        fix.lon_deg = lon;
        fix.altitude_m = 180.0f;
        fix.horizontal_accuracy_m = 4.0f;
        fix.speed_mps = static_cast<float>(speed_mps);
        if (tv_rec_wal_append_fix(wal, &fix) != TV_REC_OK) {
            std::fprintf(stderr, "WAL append failed\n");
            tv_rec_wal_close(wal);
            ::unlink(wal_path.c_str());
            return EXIT_FAILURE;
        }
        ts += 1000LL;
        cur_lat += dlat_s;
    }
    (void)tv_rec_wal_close(wal);

    // 3. Simulate sudden power loss by appending 5 corrupt trailing bytes
    {
        std::ofstream ofs(wal_path, std::ios::binary | std::ios::app);
        const char tail[5] = {0x11, 0x22, 0x33, 0x44, 0x55};
        ofs.write(tail, sizeof(tail));
    }

    // 4. Recover WAL
    tv_rec_wal_recovery_t rec{};
    if (tv_rec_wal_recover(wal_path.c_str(), 30000, &rec) != TV_REC_OK ||
        rec.fix_count != 52u || rec.dropped_corrupt_tail != 1u || rec.segment_count != 2u ||
        rec.gap_break_count != 1u) {
        std::fprintf(stderr, "WAL recovery verification failed (fixes=%zu segs=%u gaps=%u)\n",
                     rec.fix_count, rec.segment_count, rec.gap_break_count);
        tv_rec_wal_recovery_free(&rec);
        ::unlink(wal_path.c_str());
        return EXIT_FAILURE;
    }
    ::unlink(wal_path.c_str());

    // 5. Run DEM-aware segment anti-cheat
    DemoDem dem{origin_lat, split_lat};
    tv_rec_anticheat_result_t ac{};
    if (tv_rec_classify_segments(rec.fixes, rec.fix_count, &demo_dem_elevation, &dem, &ac) !=
            TV_REC_OK ||
        ac.suspected_motorized_count != 1u || ac.segment_count < 2u ||
        ac.segments[0].classification != TV_REC_SEG_CLEAN) {
        std::fprintf(stderr, "Anti-cheat verification failed (segs=%zu motorized=%u)\n",
                     ac.segment_count, ac.suspected_motorized_count);
        tv_rec_anticheat_result_free(&ac);
        tv_rec_wal_recovery_free(&rec);
        return EXIT_FAILURE;
    }

    // 6. Apply geometric circle clipping across mid-track circle + deterministic seeded 50..150 m trim
    tv_rec_circle_t mask_circle{split_lat, lon, 120.0};
    tv_rec_clip_config_t clip_cfg{0x20261207ULL, 50.0, 150.0};
    tv_rec_clipped_track_t clipped{};
    if (tv_rec_clip_circles(rec.fixes, rec.fix_count, &mask_circle, 1u, &clip_cfg, &clipped) !=
            TV_REC_OK ||
        clipped.segment_count < 2u || clipped.applied_trim_m < 50.0 ||
        clipped.applied_trim_m > 150.0) {
        std::fprintf(stderr, "Circle clip verification failed (segs=%u trim=%.2f)\n",
                     clipped.segment_count, clipped.applied_trim_m);
        tv_rec_clipped_track_free(&clipped);
        tv_rec_anticheat_result_free(&ac);
        tv_rec_wal_recovery_free(&rec);
        return EXIT_FAILURE;
    }

    // 7. Encode & decode spatial cellset (delta-varint + header version)
    const uint64_t sample_cells[4] = {
        0x8a1f1d48801ffffULL,
        0x8a1f1d488007fffULL,
        0x8a1f1d48800ffffULL,
        0x8a1f1d488017fffULL,
    };
    tv_rec_buffer_t cell_buf{};
    uint8_t h3_major = 0u;
    uint64_t* decoded_cells = nullptr;
    size_t decoded_count = 0u;
    if (tv_rec_cellset_encode(sample_cells, 4u, &cell_buf) != TV_REC_OK ||
        tv_rec_cellset_decode(cell_buf.data, cell_buf.len, &h3_major, &decoded_cells,
                              &decoded_count) != TV_REC_OK ||
        h3_major != 4u || decoded_count != 4u) {
        std::fprintf(stderr, "Cellset round-trip failed\n");
        tv_rec_cellset_free(decoded_cells);
        tv_rec_buffer_free(&cell_buf);
        tv_rec_clipped_track_free(&clipped);
        tv_rec_anticheat_result_free(&ac);
        tv_rec_wal_recovery_free(&rec);
        return EXIT_FAILURE;
    }

    std::printf(
        "ride-recording-core standalone demo: PASS "
        "(ABI=%u, H3=%u, gpx_pts=%zu, wal_recovered=%zu, wal_gaps=%u, "
        "ac_clean_first=%d, ac_motorized=%u, clipped_segs=%u, trim_m=%.1f, "
        "cellset_bytes=%zu, decoded_cells=%zu)\n",
        tv_rec_abi_version(),
        tv_rec_h3_pin_major(),
        fixture_pts,
        rec.fix_count,
        rec.gap_break_count,
        static_cast<int>(ac.segments[0].classification == TV_REC_SEG_CLEAN),
        ac.suspected_motorized_count,
        clipped.segment_count,
        clipped.applied_trim_m,
        cell_buf.len,
        decoded_count);

    tv_rec_cellset_free(decoded_cells);
    tv_rec_buffer_free(&cell_buf);
    tv_rec_clipped_track_free(&clipped);
    tv_rec_anticheat_result_free(&ac);
    tv_rec_wal_recovery_free(&rec);
    return EXIT_SUCCESS;
}
