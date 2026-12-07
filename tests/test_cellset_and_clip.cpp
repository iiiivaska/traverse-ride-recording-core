#include "tv_rec_core.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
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

#define EXPECT_NEAR(a, b, eps)                                                                 \
    do {                                                                                       \
        if (std::fabs((a) - (b)) > (eps)) {                                                    \
            std::fprintf(stderr, "FAIL %s:%d: |%g - %g| > %g\n", __FILE__, __LINE__,           \
                         static_cast<double>(a), static_cast<double>(b),                       \
                         static_cast<double>(eps));                                            \
            ++g_failures;                                                                      \
        }                                                                                      \
    } while (0)

constexpr double kEarthRadiusM = 6371008.8;
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

double haversine_m(double lat1, double lon1, double lat2, double lon2) {
    const double dlat = (lat2 - lat1) * kDegToRad;
    const double dlon = (lon2 - lon1) * kDegToRad;
    const double a = std::sin(dlat * 0.5) * std::sin(dlat * 0.5) +
                     std::cos(lat1 * kDegToRad) * std::cos(lat2 * kDegToRad) *
                         std::sin(dlon * 0.5) * std::sin(dlon * 0.5);
    return 2.0 * kEarthRadiusM * std::asin(std::sqrt(a > 1.0 ? 1.0 : a));
}

void test_cellset_encode_decode_and_golden(const char* golden_path) {
    // 1. Unsorted + duplicate input -> sorted unique delta-varint round-trip
    const uint64_t raw_ids[7] = {
        0x8a1f1d488027fffULL,
        0x8a1f1d488007fffULL,
        0x8a1f1d488017fffULL,
        0x8a1f1d488007fffULL, // duplicate
        0x8a1f1d48800ffffULL,
        0x8a1f1d48801ffffULL,
        0x8a1f1d488017fffULL, // duplicate
    };

    tv_rec_buffer_t enc{};
    EXPECT_EQ(tv_rec_cellset_encode(raw_ids, 7u, &enc), TV_REC_OK);
    EXPECT_TRUE(enc.data != nullptr && enc.len >= 3u);
    if (enc.data != nullptr && enc.len >= 2u) {
        EXPECT_EQ(enc.data[0], TV_REC_CELLSET_FORMAT_VERSION_V1);
        EXPECT_EQ(enc.data[1], TV_REC_H3_PIN_MAJOR);
    }

    uint8_t h3_major = 0u;
    uint64_t* decoded = nullptr;
    size_t decoded_count = 0u;
    EXPECT_EQ(tv_rec_cellset_decode(enc.data, enc.len, &h3_major, &decoded, &decoded_count),
              TV_REC_OK);
    EXPECT_EQ(h3_major, 4u);
    EXPECT_EQ(decoded_count, 5u);
    if (decoded_count == 5u) {
        EXPECT_EQ(decoded[0], 0x8a1f1d488007fffULL);
        EXPECT_EQ(decoded[1], 0x8a1f1d48800ffffULL);
        EXPECT_EQ(decoded[2], 0x8a1f1d488017fffULL);
        EXPECT_EQ(decoded[3], 0x8a1f1d48801ffffULL);
        EXPECT_EQ(decoded[4], 0x8a1f1d488027fffULL);
    }

    // 2. Compare byte-for-byte against fixtures/hexset_v1_golden.bin (verbatim N-1 guarantee)
    std::ifstream ifs(golden_path, std::ios::binary);
    EXPECT_TRUE(ifs.good());
    std::vector<uint8_t> golden((std::istreambuf_iterator<char>(ifs)),
                                std::istreambuf_iterator<char>());
    EXPECT_EQ(golden.size(), enc.len);
    if (golden.size() == enc.len) {
        EXPECT_EQ(std::memcmp(golden.data(), enc.data, enc.len), 0);
    }

    uint8_t g_h3 = 0u;
    uint64_t* g_ids = nullptr;
    size_t g_count = 0u;
    EXPECT_EQ(tv_rec_cellset_decode(golden.data(), golden.size(), &g_h3, &g_ids, &g_count),
              TV_REC_OK);
    EXPECT_EQ(g_h3, 4u);
    EXPECT_EQ(g_count, 5u);
    if (g_count == 5u && decoded_count == 5u) {
        EXPECT_EQ(std::memcmp(g_ids, decoded, 5u * sizeof(uint64_t)), 0);
    }

    tv_rec_cellset_free(g_ids);
    tv_rec_cellset_free(decoded);
    tv_rec_buffer_free(&enc);

    // 3. Corrupt & unsupported version rejections
    const uint8_t future_ver[3] = {2u, 4u, 0u};
    uint64_t* bad_ids = nullptr;
    size_t bad_cnt = 0u;
    EXPECT_EQ(tv_rec_cellset_decode(future_ver, sizeof(future_ver), nullptr, &bad_ids, &bad_cnt),
              TV_REC_ERR_UNSUPPORTED_VERSION);
    const uint8_t truncated[4] = {1u, 4u, 2u, 0x80u};
    EXPECT_EQ(tv_rec_cellset_decode(truncated, sizeof(truncated), nullptr, &bad_ids, &bad_cnt),
              TV_REC_ERR_CORRUPT_DATA);
}

void test_hypothesis3_circle_clip_pass_through_and_seeded_trim() {
    // Straight segment crossing directly through circle center (52.5150, 13.3600):
    // Start is 600 m south of center; end is 600 m north of center; radius = 200 m.
    // Both endpoints are OUTSIDE the circle, yet the segment cuts straight across its center!
    const double clat = 52.5150;
    const double clon = 13.3600;
    const double dlat_600m = 600.0 / 111195.0;

    tv_rec_gps_fix_t pts[2]{};
    pts[0].timestamp_ms = 1767254400000LL;
    pts[0].lat_deg = clat - dlat_600m;
    pts[0].lon_deg = clon;
    pts[0].segment_index = 0u;

    pts[1].timestamp_ms = 1767254520000LL;
    pts[1].lat_deg = clat + dlat_600m;
    pts[1].lon_deg = clon;
    pts[1].segment_index = 0u;

    tv_rec_circle_t circle{clat, clon, 200.0};
    tv_rec_clip_config_t cfg{0xC0FFEE1234567890ULL, 0.0, 0.0}; // Default 50..150 m trim

    tv_rec_clipped_track_t clipped{};
    EXPECT_EQ(tv_rec_clip_circles(pts, 2u, &circle, 1u, &cfg, &clipped), TV_REC_OK);

    // Must be split into 2 distinct segments (ZERO chord crossing through the circle!)
    EXPECT_EQ(clipped.segment_count, 2u);
    EXPECT_EQ(clipped.point_count, 4u);
    EXPECT_TRUE(clipped.applied_trim_m >= 50.0 && clipped.applied_trim_m <= 150.0);

    if (clipped.point_count == 4u) {
        EXPECT_EQ(clipped.points[0].segment_index, 0u);
        EXPECT_EQ(clipped.points[1].segment_index, 0u);
        EXPECT_EQ(clipped.points[2].segment_index, 1u);
        EXPECT_EQ(clipped.points[3].segment_index, 1u);

        // Every surviving point MUST lie outside radius + applied_trim_m (minus tiny geodetic tolerance)
        const double expected_clearance = 200.0 + clipped.applied_trim_m;
        const double d_enter_trimmed =
            haversine_m(clipped.points[1].lat_deg, clipped.points[1].lon_deg, clat, clon);
        const double d_exit_trimmed =
            haversine_m(clipped.points[2].lat_deg, clipped.points[2].lon_deg, clat, clon);

        EXPECT_NEAR(d_enter_trimmed, expected_clearance, 2.0);
        EXPECT_NEAR(d_exit_trimmed, expected_clearance, 2.0);
        EXPECT_TRUE(clipped.points[1].lat_deg < clat);
        EXPECT_TRUE(clipped.points[2].lat_deg > clat);
    }

    // Determinism check: identical seed produces bit-identical trim and coordinates
    tv_rec_clipped_track_t clipped_same{};
    EXPECT_EQ(tv_rec_clip_circles(pts, 2u, &circle, 1u, &cfg, &clipped_same), TV_REC_OK);
    EXPECT_EQ(clipped_same.point_count, clipped.point_count);
    EXPECT_NEAR(clipped_same.applied_trim_m, clipped.applied_trim_m, 1e-12);
    if (clipped_same.point_count == clipped.point_count) {
        EXPECT_NEAR(clipped_same.points[1].lat_deg, clipped.points[1].lat_deg, 1e-12);
    }

    // Different seed produces a different trim in [50, 150] m
    tv_rec_clip_config_t cfg2{0x9999999999999999ULL, 0.0, 0.0};
    tv_rec_clipped_track_t clipped_diff{};
    EXPECT_EQ(tv_rec_clip_circles(pts, 2u, &circle, 1u, &cfg2, &clipped_diff), TV_REC_OK);
    EXPECT_TRUE(clipped_diff.applied_trim_m >= 50.0 && clipped_diff.applied_trim_m <= 150.0);
    EXPECT_TRUE(std::fabs(clipped_diff.applied_trim_m - clipped.applied_trim_m) > 0.1);

    tv_rec_clipped_track_free(&clipped_diff);
    tv_rec_clipped_track_free(&clipped_same);
    tv_rec_clipped_track_free(&clipped);
}

void test_circle_clip_start_and_end_inside_circle() {
    // Track starts inside circle A (0m), goes 1000m north, and ends inside circle B (1000m)
    const double base_lat = 52.5050;
    const double base_lon = 13.3600;
    std::vector<tv_rec_gps_fix_t> pts;
    for (int i = 0; i <= 100; ++i) {
        tv_rec_gps_fix_t f{};
        f.timestamp_ms = 1767254400000LL + i * 1000LL;
        f.lat_deg = base_lat + (static_cast<double>(i) * 10.0) / 111195.0;
        f.lon_deg = base_lon;
        f.segment_index = 0u;
        pts.push_back(f);
    }

    tv_rec_circle_t circles[2] = {
        {base_lat, base_lon, 150.0},
        {base_lat + 1000.0 / 111195.0, base_lon, 150.0},
    };
    tv_rec_clip_config_t cfg{42ULL, 50.0, 150.0};
    tv_rec_clipped_track_t clipped{};
    EXPECT_EQ(tv_rec_clip_circles(pts.data(), pts.size(), circles, 2u, &cfg, &clipped), TV_REC_OK);
    EXPECT_EQ(clipped.segment_count, 1u);
    EXPECT_TRUE(clipped.point_count >= 2u);

    const double min_clearance = 150.0 + clipped.applied_trim_m - 2.0;
    for (size_t i = 0; i < clipped.point_count; ++i) {
        const double d0 = haversine_m(clipped.points[i].lat_deg, clipped.points[i].lon_deg,
                                      circles[0].center_lat_deg, circles[0].center_lon_deg);
        const double d1 = haversine_m(clipped.points[i].lat_deg, clipped.points[i].lon_deg,
                                      circles[1].center_lat_deg, circles[1].center_lon_deg);
        EXPECT_TRUE(d0 >= min_clearance);
        EXPECT_TRUE(d1 >= min_clearance);
    }
    tv_rec_clipped_track_free(&clipped);

    // Regression: vertex landing directly on the exact circle perimeter on exit still triggers trim
    const double r_deg = 200.0 / (kEarthRadiusM * kDegToRad);
    tv_rec_gps_fix_t boundary_pts[3]{};
    boundary_pts[0].timestamp_ms = 1767254400000LL;
    boundary_pts[0].lat_deg = base_lat;
    boundary_pts[0].lon_deg = base_lon;
    boundary_pts[1].timestamp_ms = 1767254410000LL;
    boundary_pts[1].lat_deg = base_lat + r_deg; // exact perimeter
    boundary_pts[1].lon_deg = base_lon;
    boundary_pts[2].timestamp_ms = 1767254440000LL;
    boundary_pts[2].lat_deg = base_lat + 600.0 / (kEarthRadiusM * kDegToRad);
    boundary_pts[2].lon_deg = base_lon;

    tv_rec_circle_t exact_c{base_lat, base_lon, 200.0};
    tv_rec_clipped_track_t exact_out{};
    EXPECT_EQ(tv_rec_clip_circles(boundary_pts, 3u, &exact_c, 1u, &cfg, &exact_out), TV_REC_OK);
    EXPECT_EQ(exact_out.segment_count, 1u);
    EXPECT_EQ(exact_out.point_count, 2u);
    if (exact_out.point_count == 2u) {
        const double d_start = haversine_m(exact_out.points[0].lat_deg, exact_out.points[0].lon_deg,
                                           base_lat, base_lon);
        EXPECT_NEAR(d_start, 200.0 + exact_out.applied_trim_m, 2.0);
    }
    tv_rec_clipped_track_free(&exact_out);
}

void test_circle_clip_antimeridian_wrap() {
    // Codex P1 regression: circle at (0, 179.999) radius 500 m; track starts at (0, -179.999)
    // which is ~222 m away across ±180°, ending at (0, -179.990) (~1223 m away).
    tv_rec_gps_fix_t pts[2]{};
    pts[0].timestamp_ms = 1767254400000LL;
    pts[0].lat_deg = 0.0;
    pts[0].lon_deg = -179.999;
    pts[0].segment_index = 0u;

    pts[1].timestamp_ms = 1767254500000LL;
    pts[1].lat_deg = 0.0;
    pts[1].lon_deg = -179.990;
    pts[1].segment_index = 0u;

    tv_rec_circle_t circle{0.0, 179.999, 500.0};
    tv_rec_clip_config_t cfg{12345ULL, 50.0, 150.0};

    tv_rec_clipped_track_t out{};
    EXPECT_EQ(tv_rec_clip_circles(pts, 2u, &circle, 1u, &cfg, &out), TV_REC_OK);
    EXPECT_EQ(out.segment_count, 1u);
    EXPECT_EQ(out.point_count, 2u);
    if (out.point_count == 2u) {
        const double d_start = haversine_m(out.points[0].lat_deg, out.points[0].lon_deg,
                                           circle.center_lat_deg, circle.center_lon_deg);
        EXPECT_NEAR(d_start, 500.0 + out.applied_trim_m, 3.0);
        // Ensure interpolated longitude stays near -180° and never wraps toward 0°
        EXPECT_TRUE(out.points[0].lon_deg < -179.90);
    }
    tv_rec_clipped_track_free(&out);

    // Also test pass-through directly across ±180° from 179.992 to -179.992 through circle at (0, 179.999)
    tv_rec_gps_fix_t cross[2]{};
    cross[0].timestamp_ms = 1767254400000LL;
    cross[0].lat_deg = 0.0;
    cross[0].lon_deg = 179.992;
    cross[0].segment_index = 0u;

    cross[1].timestamp_ms = 1767254500000LL;
    cross[1].lat_deg = 0.0;
    cross[1].lon_deg = -179.992;
    cross[1].segment_index = 0u;

    tv_rec_clipped_track_t cross_out{};
    EXPECT_EQ(tv_rec_clip_circles(cross, 2u, &circle, 1u, &cfg, &cross_out), TV_REC_OK);
    EXPECT_EQ(cross_out.segment_count, 2u);
    EXPECT_EQ(cross_out.point_count, 4u);
    if (cross_out.point_count == 4u) {
        for (size_t i = 0; i < 4u; ++i) {
            const double d = haversine_m(cross_out.points[i].lat_deg, cross_out.points[i].lon_deg,
                                         circle.center_lat_deg, circle.center_lon_deg);
            EXPECT_TRUE(d >= 500.0 + cross_out.applied_trim_m - 3.0);
            EXPECT_TRUE(std::fabs(cross_out.points[i].lon_deg) > 179.90);
        }
    }
    tv_rec_clipped_track_free(&cross_out);

    // Codex P0 regression: high-latitude spherical geometry (circle at (89.99, 0), R = 1500 m;
    // segment (89.99, 80) -> (89.99, 81) lies completely inside at ~1429 m / ~1444 m).
    tv_rec_gps_fix_t polar[2]{};
    polar[0].timestamp_ms = 1767254400000LL;
    polar[0].lat_deg = 89.99;
    polar[0].lon_deg = 80.0;
    polar[1].timestamp_ms = 1767254410000LL;
    polar[1].lat_deg = 89.99;
    polar[1].lon_deg = 81.0;

    tv_rec_circle_t polar_circle{89.99, 0.0, 1500.0};
    tv_rec_clipped_track_t polar_out{};
    EXPECT_EQ(tv_rec_clip_circles(polar, 2u, &polar_circle, 1u, &cfg, &polar_out), TV_REC_OK);
    EXPECT_EQ(polar_out.point_count, 0u);
    EXPECT_EQ(polar_out.segment_count, 0u);
    tv_rec_clipped_track_free(&polar_out);

    // High-latitude 70°N pass-through verifying every surviving point satisfies exact haversine clearance
    tv_rec_gps_fix_t arctic[2]{};
    arctic[0].timestamp_ms = 1767254400000LL;
    arctic[0].lat_deg = 70.0;
    arctic[0].lon_deg = 20.0 - 0.05;
    arctic[1].timestamp_ms = 1767254500000LL;
    arctic[1].lat_deg = 70.0;
    arctic[1].lon_deg = 20.0 + 0.05;

    tv_rec_circle_t arctic_circle{70.0, 20.0, 500.0};
    tv_rec_clipped_track_t arctic_out{};
    EXPECT_EQ(tv_rec_clip_circles(arctic, 2u, &arctic_circle, 1u, &cfg, &arctic_out), TV_REC_OK);
    EXPECT_EQ(arctic_out.segment_count, 2u);
    EXPECT_EQ(arctic_out.point_count, 4u);
    for (size_t i = 0; i < arctic_out.point_count; ++i) {
        const double d = haversine_m(arctic_out.points[i].lat_deg, arctic_out.points[i].lon_deg,
                                     arctic_circle.center_lat_deg, arctic_circle.center_lon_deg);
        EXPECT_TRUE(d >= 500.0 + arctic_out.applied_trim_m - 2.0);
    }
    tv_rec_clipped_track_free(&arctic_out);
}

} // namespace

int main(int argc, char** argv) {
    if (argc > 1) {
        test_cellset_encode_decode_and_golden(argv[1]);
    } else {
        std::fprintf(stderr, "FAIL: missing hexset_v1_golden.bin path argument\n");
        ++g_failures;
    }
    test_hypothesis3_circle_clip_pass_through_and_seeded_trim();
    test_circle_clip_start_and_end_inside_circle();
    test_circle_clip_antimeridian_wrap();

    if (g_failures != 0) {
        std::fprintf(stderr, "test_cellset_and_clip: %d failure(s)\n", g_failures);
        return EXIT_FAILURE;
    }
    std::printf("test_cellset_and_clip: PASS\n");
    return EXIT_SUCCESS;
}
