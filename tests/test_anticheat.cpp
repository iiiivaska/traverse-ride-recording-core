#include "tv_rec_core.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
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

constexpr double kMetersPerDegLat = 111195.0;

// Helper to synthesize a straight northbound synthetic track inside Berlin Tiergarten bbox
std::vector<tv_rec_gps_fix_t> build_track(
    double start_lat,
    double start_lon,
    double speed_kmh,
    int seconds,
    int64_t start_ts_ms = 1767254400000LL
) {
    std::vector<tv_rec_gps_fix_t> pts;
    const double speed_mps = speed_kmh / 3.6;
    const double dlat_per_sec = speed_mps / kMetersPerDegLat;
    for (int s = 0; s <= seconds; ++s) {
        tv_rec_gps_fix_t f{};
        f.timestamp_ms = start_ts_ms + static_cast<int64_t>(s) * 1000LL;
        f.lat_deg = start_lat + static_cast<double>(s) * dlat_per_sec;
        f.lon_deg = start_lon;
        f.altitude_m = 50.0f;
        f.horizontal_accuracy_m = 4.0f;
        f.speed_mps = static_cast<float>(speed_mps);
        f.segment_index = 0;
        pts.push_back(f);
    }
    return pts;
}

struct SlopeDemCtx {
    double origin_lat;
    double grade_pct; // e.g. -6.0 for -6% descent, +1.0 for +1% climb
};

int linear_slope_dem(double lat, double /*lon*/, void* ctx, double* out_elev_m) {
    auto* dem = static_cast<const SlopeDemCtx*>(ctx);
    const double dist_m = (lat - dem->origin_lat) * kMetersPerDegLat;
    *out_elev_m = 200.0 + dist_m * (dem->grade_pct / 100.0);
    return 1;
}

void test_hypothesis4_fast_descent_vs_motorized_flat_uphill() {
    // Part A: 58 km/h on -6% descent for 35 seconds -> MUST stay CLEAN
    {
        auto pts = build_track(52.502, 13.350, 58.0, 35);
        SlopeDemCtx dem{52.502, -6.0};
        tv_rec_anticheat_result_t res{};
        EXPECT_EQ(tv_rec_classify_segments(pts.data(), pts.size(), &linear_slope_dem, &dem, &res),
                  TV_REC_OK);
        EXPECT_EQ(res.suspected_motorized_count, 0u);
        EXPECT_TRUE(res.segment_count >= 1u);
        for (size_t i = 0; i < res.segment_count; ++i) {
            EXPECT_EQ(res.segments[i].classification, TV_REC_SEG_CLEAN);
        }
        tv_rec_anticheat_result_free(&res);
    }

    // Part B: 58 km/h on +1% climb for 35 seconds (> 25s) -> MUST be SUSPECTED_MOTORIZED
    {
        auto pts = build_track(52.502, 13.350, 58.0, 35);
        SlopeDemCtx dem{52.502, +1.0};
        tv_rec_anticheat_result_t res{};
        EXPECT_EQ(tv_rec_classify_segments(pts.data(), pts.size(), &linear_slope_dem, &dem, &res),
                  TV_REC_OK);
        EXPECT_TRUE(res.suspected_motorized_count >= 1u);
        bool saw_motorized = false;
        for (size_t i = 0; i < res.segment_count; ++i) {
            if (res.segments[i].classification == TV_REC_SEG_SUSPECTED_MOTORIZED) {
                saw_motorized = true;
            }
        }
        EXPECT_TRUE(saw_motorized);
        tv_rec_anticheat_result_free(&res);
    }
}

void test_pedal_assist_45kmh_passes_clean() {
    auto pts = build_track(52.502, 13.350, 44.8, 40);
    SlopeDemCtx dem{52.502, 0.5};
    tv_rec_anticheat_result_t res{};
    EXPECT_EQ(tv_rec_classify_segments(pts.data(), pts.size(), &linear_slope_dem, &dem, &res),
              TV_REC_OK);
    EXPECT_EQ(res.suspected_motorized_count, 0u);
    EXPECT_EQ(res.segment_count, 1u);
    if (res.segment_count == 1u) {
        EXPECT_EQ(res.segments[0].classification, TV_REC_SEG_CLEAN);
    }
    tv_rec_anticheat_result_free(&res);
}

void test_extreme_speed_over_75kmh_flagged_even_downhill() {
    auto pts = build_track(52.502, 13.350, 82.0, 10);
    SlopeDemCtx dem{52.502, -8.0};
    tv_rec_anticheat_result_t res{};
    EXPECT_EQ(tv_rec_classify_segments(pts.data(), pts.size(), &linear_slope_dem, &dem, &res),
              TV_REC_OK);
    EXPECT_TRUE(res.suspected_motorized_count >= 1u);
    tv_rec_anticheat_result_free(&res);
}

void test_short_gap_interpolation_and_teleport_break() {
    std::vector<tv_rec_gps_fix_t> pts;
    const int64_t t0 = 1767254400000LL;
    auto push = [&](int64_t dt_s, double d_north_m, float acc = 4.0f) {
        tv_rec_gps_fix_t f{};
        f.timestamp_ms = t0 + dt_s * 1000LL;
        f.lat_deg = 52.502 + d_north_m / kMetersPerDegLat;
        f.lon_deg = 13.350;
        f.altitude_m = 35.0f;
        f.horizontal_accuracy_m = acc;
        f.speed_mps = 6.0f;
        pts.push_back(f);
    };

    // Normal 1Hz cycling at 7 m/s (~25 km/h)
    push(0, 0.0);
    push(1, 7.0);
    push(2, 14.0);
    // 20-second underpass dropout covering 140m (< 300m at 25.2 km/h <= 45 km/h) -> INTERPOLATED_GAP
    push(22, 154.0);
    push(23, 161.0);
    // Sudden 600m teleport jump in 2 seconds -> BREAK_TELEPORT
    push(25, 761.0);
    push(26, 768.0);

    tv_rec_anticheat_result_t res{};
    EXPECT_EQ(tv_rec_classify_segments(pts.data(), pts.size(), nullptr, nullptr, &res), TV_REC_OK);
    EXPECT_EQ(res.interpolation_gap_count, 1u);
    EXPECT_EQ(res.teleport_break_count, 1u);

    bool saw_interp = false;
    bool saw_teleport = false;
    for (size_t i = 0; i < res.segment_count; ++i) {
        if (res.segments[i].classification == TV_REC_SEG_INTERPOLATED_GAP &&
            res.segments[i].needs_interpolation == 1u) {
            saw_interp = true;
        }
        if (res.segments[i].classification == TV_REC_SEG_BREAK_TELEPORT) {
            saw_teleport = true;
        }
    }
    EXPECT_TRUE(saw_interp);
    EXPECT_TRUE(saw_teleport);
    tv_rec_anticheat_result_free(&res);
}

void test_drift_filtering_accuracy_and_stationary_cluster() {
    std::vector<tv_rec_gps_fix_t> pts;
    const int64_t t0 = 1767254400000LL;
    auto push = [&](int64_t dt_s, double d_north_m, float acc, float spd) {
        tv_rec_gps_fix_t f{};
        f.timestamp_ms = t0 + dt_s * 1000LL;
        f.lat_deg = 52.510 + d_north_m / kMetersPerDegLat;
        f.lon_deg = 13.350;
        f.altitude_m = 35.0f;
        f.horizontal_accuracy_m = acc;
        f.speed_mps = spd;
        pts.push_back(f);
    };

    push(0, 0.0, 5.0f, 0.0f);   // Anchor
    push(1, 3.0, 55.0f, 0.2f);  // Rejected: accuracy > 40m
    push(2, 0.2, 5.0f, 0.1f);   // Rejected: stationary drift (<15m radius, ~0 speed)
    push(3, 0.3, 5.0f, 0.1f);   // Rejected: stationary drift
    push(4, 0.1, 5.0f, 0.05f);  // Rejected: stationary drift
    push(10, 40.0, 5.0f, 6.6f); // Resumed movement
    push(11, 47.0, 5.0f, 7.0f);

    tv_rec_anticheat_result_t res{};
    EXPECT_EQ(tv_rec_classify_segments(pts.data(), pts.size(), nullptr, nullptr, &res), TV_REC_OK);
    EXPECT_EQ(res.point_count, pts.size());
    EXPECT_EQ(res.drift_filtered_count, 4u);
    EXPECT_EQ(res.point_discarded[0], 0u);
    EXPECT_EQ(res.point_discarded[1], 1u);
    EXPECT_EQ(res.point_discarded[2], 1u);
    EXPECT_EQ(res.point_discarded[3], 1u);
    EXPECT_EQ(res.point_discarded[4], 1u);
    EXPECT_EQ(res.point_discarded[5], 0u);
    EXPECT_EQ(res.point_discarded[6], 0u);
    tv_rec_anticheat_result_free(&res);
}

void test_descent_followed_by_car_tail_splits_cleanly() {
    // 20s descent at 56 km/h (-5%) followed by 30s car-tail at 60 km/h (0% flat)
    auto pts = build_track(52.502, 13.350, 56.0, 20, 1767254400000LL);
    const double split_lat = pts.back().lat_deg;
    const int64_t split_ts = pts.back().timestamp_ms;
    auto tail = build_track(split_lat, 13.350, 60.0, 30, split_ts);
    pts.insert(pts.end(), tail.begin() + 1, tail.end());

    struct SplitDem {
        double origin_lat;
        double split_lat;
    } dem{52.502, split_lat};

    auto split_dem_fn = [](double lat, double /*lon*/, void* ctx, double* out_elev) -> int {
        auto* d = static_cast<const SplitDem*>(ctx);
        if (lat <= d->split_lat) {
            const double dist = (lat - d->origin_lat) * kMetersPerDegLat;
            *out_elev = 250.0 - dist * 0.05; // -5%
        } else {
            const double base = 250.0 - (d->split_lat - d->origin_lat) * kMetersPerDegLat * 0.05;
            *out_elev = base; // 0% flat
        }
        return 1;
    };

    tv_rec_anticheat_result_t res{};
    EXPECT_EQ(tv_rec_classify_segments(pts.data(), pts.size(), split_dem_fn, &dem, &res),
              TV_REC_OK);
    EXPECT_TRUE(res.segment_count >= 2u);
    EXPECT_EQ(res.segments[0].classification, TV_REC_SEG_CLEAN);
    EXPECT_EQ(res.segments[res.segment_count - 1].classification, TV_REC_SEG_SUSPECTED_MOTORIZED);
    EXPECT_EQ(res.suspected_motorized_count, 1u);
    tv_rec_anticheat_result_free(&res);
}

void test_single_point_segments_preserve_breaks() {
    // Codex P1 regression: 3 single-point segments (segment_index = 0, 1, 2) separated by gaps
    // MUST remain 3 distinct segments with distinct output_segment_ids, never merged into [0, 3).
    tv_rec_gps_fix_t pts[3]{};
    pts[0].timestamp_ms = 1767254400000LL;
    pts[0].lat_deg = 52.502;
    pts[0].lon_deg = 13.350;
    pts[0].horizontal_accuracy_m = 4.0f;
    pts[0].segment_index = 0u;

    pts[1].timestamp_ms = 1767254600000LL;
    pts[1].lat_deg = 52.512;
    pts[1].lon_deg = 13.360;
    pts[1].horizontal_accuracy_m = 4.0f;
    pts[1].segment_index = 1u;

    pts[2].timestamp_ms = 1767254900000LL;
    pts[2].lat_deg = 52.522;
    pts[2].lon_deg = 13.370;
    pts[2].horizontal_accuracy_m = 4.0f;
    pts[2].segment_index = 2u;

    tv_rec_anticheat_result_t res{};
    EXPECT_EQ(tv_rec_classify_segments(pts, 3u, nullptr, nullptr, &res), TV_REC_OK);
    EXPECT_EQ(res.segment_count, 3u);
    if (res.segment_count == 3u) {
        for (size_t i = 0; i < 3u; ++i) {
            EXPECT_EQ(res.segments[i].start_index, i);
            EXPECT_EQ(res.segments[i].end_index, i + 1u);
            EXPECT_EQ(res.segments[i].output_segment_id, static_cast<uint32_t>(i));
            EXPECT_EQ(res.segments[i].classification, TV_REC_SEG_CLEAN);
        }
    }
    tv_rec_anticheat_result_free(&res);
}

void test_timeless_track_preserves_distance_and_marks_unverified() {
    // Codex P1 regression: GPX without <time> emits timestamp_ms == 0.
    // Must preserve geometric distance (~222 m) and mark UNVERIFIED_NO_TIMESTAMP (never CLEAN with 0 m).
    tv_rec_gps_fix_t pts[3]{};
    pts[0].lat_deg = 0.0;
    pts[0].lon_deg = 0.0;
    pts[1].lat_deg = 0.0;
    pts[1].lon_deg = 0.001;
    pts[2].lat_deg = 0.0;
    pts[2].lon_deg = 0.002;

    tv_rec_anticheat_result_t res{};
    EXPECT_EQ(tv_rec_classify_segments(pts, 3u, nullptr, nullptr, &res), TV_REC_OK);
    EXPECT_EQ(res.segment_count, 1u);
    if (res.segment_count == 1u) {
        EXPECT_EQ(res.segments[0].classification, TV_REC_SEG_UNVERIFIED_NO_TIMESTAMP);
        EXPECT_TRUE(res.segments[0].distance_m > 215.0 && res.segments[0].distance_m < 230.0);
    }
    tv_rec_anticheat_result_free(&res);
}

void test_long_motorized_track_linear_complexity() {
    auto pts = build_track(0.0, 0.0, 55.0, 20000);
    tv_rec_anticheat_result_t res{};
    EXPECT_EQ(tv_rec_classify_segments(pts.data(), pts.size(), nullptr, nullptr, &res), TV_REC_OK);
    EXPECT_EQ(res.segment_count, 1u);
    EXPECT_EQ(res.suspected_motorized_count, 1u);
    if (res.segment_count == 1u) {
        EXPECT_EQ(res.segments[0].classification, TV_REC_SEG_SUSPECTED_MOTORIZED);
        EXPECT_EQ(res.segments[0].start_index, 0u);
        EXPECT_EQ(res.segments[0].end_index, pts.size());
    }
    tv_rec_anticheat_result_free(&res);
}

void test_duplicate_timestamp_cannot_bypass_teleport_detection() {
    tv_rec_gps_fix_t pts[3]{};
    pts[0].timestamp_ms = 1000LL;
    pts[0].lat_deg = 0.0;
    pts[0].lon_deg = 0.0;
    pts[0].horizontal_accuracy_m = 4.0f;

    pts[1].timestamp_ms = 1000LL;
    pts[1].lat_deg = 0.0;
    pts[1].lon_deg = 101.5 / kMetersPerDegLat;
    pts[1].horizontal_accuracy_m = 4.0f;

    pts[2].timestamp_ms = 2000LL;
    pts[2].lat_deg = 0.0;
    pts[2].lon_deg = 102.5 / kMetersPerDegLat;
    pts[2].horizontal_accuracy_m = 4.0f;

    tv_rec_anticheat_result_t res{};
    EXPECT_EQ(tv_rec_classify_segments(pts, 3u, nullptr, nullptr, &res), TV_REC_OK);
    EXPECT_EQ(res.point_discarded[1], 1u);
    EXPECT_EQ(res.teleport_break_count, 1u);
    tv_rec_anticheat_result_free(&res);
}

} // namespace

int main() {
    test_hypothesis4_fast_descent_vs_motorized_flat_uphill();
    test_pedal_assist_45kmh_passes_clean();
    test_extreme_speed_over_75kmh_flagged_even_downhill();
    test_short_gap_interpolation_and_teleport_break();
    test_drift_filtering_accuracy_and_stationary_cluster();
    test_descent_followed_by_car_tail_splits_cleanly();
    test_single_point_segments_preserve_breaks();
    test_timeless_track_preserves_distance_and_marks_unverified();
    test_long_motorized_track_linear_complexity();
    test_duplicate_timestamp_cannot_bypass_teleport_detection();

    if (g_failures != 0) {
        std::fprintf(stderr, "test_anticheat: %d failure(s)\n", g_failures);
        return EXIT_FAILURE;
    }
    std::printf("test_anticheat: PASS\n");
    return EXIT_SUCCESS;
}
