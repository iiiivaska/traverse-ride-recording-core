#include "rec_internal.h"
#include "tv_rec_core.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <new>
#include <utility>
#include <vector>

namespace traverse::rec::detail {

namespace {

constexpr double kDefaultMinTrimM = 50.0;
constexpr double kDefaultMaxTrimM = 150.0;
constexpr double kParamEps = 1e-9;

uint64_t splitmix64(uint64_t x) noexcept {
    x += 0x9E3779B97F4A7C15ULL;
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ULL;
    x = (x ^ (x >> 27)) * 0x94D049BB133111EBULL;
    return x ^ (x >> 31);
}

double deterministic_trim_distance_m(uint64_t seed, double min_trim_m, double max_trim_m) noexcept {
    if (max_trim_m <= min_trim_m) {
        return min_trim_m;
    }
    const uint64_t h = splitmix64(seed);
    // Uniform double in [0.0, 1.0)
    const double u = static_cast<double>(h >> 11) * (1.0 / 9007199254740992.0);
    return min_trim_m + u * (max_trim_m - min_trim_m);
}

struct Vec3 {
    double x;
    double y;
    double z;
};

Vec3 latlon_to_unit_vec(double lat_deg, double lon_deg) noexcept {
    const double rlat = lat_deg * kDegToRad;
    const double rlon = lon_deg * kDegToRad;
    const double clat = std::cos(rlat);
    return Vec3{clat * std::cos(rlon), clat * std::sin(rlon), std::sin(rlat)};
}

double dot3(const Vec3& a, const Vec3& b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

Vec3 sub3(const Vec3& a, const Vec3& b) noexcept {
    return Vec3{a.x - b.x, a.y - b.y, a.z - b.z};
}

Vec3 add3(const Vec3& a, const Vec3& b) noexcept {
    return Vec3{a.x + b.x, a.y + b.y, a.z + b.z};
}

Vec3 scale3(const Vec3& a, double s) noexcept {
    return Vec3{a.x * s, a.y * s, a.z * s};
}

void unit_vec_to_latlon(const Vec3& v, double& out_lat_deg, double& out_lon_deg) noexcept {
    const double norm = std::sqrt(dot3(v, v));
    if (norm <= 1e-15) {
        out_lat_deg = 0.0;
        out_lon_deg = 0.0;
        return;
    }
    const double z = std::clamp(v.z / norm, -1.0, 1.0);
    out_lat_deg = std::asin(z) * kRadToDeg;
    out_lon_deg = std::atan2(v.y, v.x) * kRadToDeg;
}

tv_rec_gps_fix_t lerp_fix(const tv_rec_gps_fix_t& a, const tv_rec_gps_fix_t& b, double t) noexcept {
    tv_rec_gps_fix_t out = a;
    if (t <= 0.0) {
        return a;
    }
    if (t >= 1.0) {
        return b;
    }
    // Great-circle chord projection on unit sphere: exact across ±180° antimeridian and high latitudes.
    const Vec3 va = latlon_to_unit_vec(a.lat_deg, a.lon_deg);
    const Vec3 vb = latlon_to_unit_vec(b.lat_deg, b.lon_deg);
    const Vec3 q = add3(va, scale3(sub3(vb, va), t));
    if (dot3(q, q) > 1e-12) {
        unit_vec_to_latlon(q, out.lat_deg, out.lon_deg);
    } else {
        out.lat_deg = a.lat_deg + (b.lat_deg - a.lat_deg) * t;
        out.lon_deg = a.lon_deg + (b.lon_deg - a.lon_deg) * t;
    }
    out.timestamp_ms = a.timestamp_ms +
                       static_cast<int64_t>(std::llround(
                           (static_cast<double>(b.timestamp_ms) -
                            static_cast<double>(a.timestamp_ms)) *
                           t));
    if (std::isfinite(a.altitude_m) && std::isfinite(b.altitude_m)) {
        out.altitude_m = static_cast<float>(a.altitude_m + (b.altitude_m - a.altitude_m) * t);
    }
    if (std::isfinite(a.horizontal_accuracy_m) && std::isfinite(b.horizontal_accuracy_m)) {
        out.horizontal_accuracy_m = static_cast<float>(
            a.horizontal_accuracy_m + (b.horizontal_accuracy_m - a.horizontal_accuracy_m) * t);
    }
    if (std::isfinite(a.speed_mps) && std::isfinite(b.speed_mps)) {
        out.speed_mps = static_cast<float>(a.speed_mps + (b.speed_mps - a.speed_mps) * t);
    }
    return out;
}

bool point_inside_any_circle(
    const tv_rec_gps_fix_t& p,
    const tv_rec_circle_t* circles,
    size_t circle_count
) noexcept {
    for (size_t c = 0; c < circle_count; ++c) {
        const double d = haversine_distance_m(
            p.lat_deg, p.lon_deg, circles[c].center_lat_deg, circles[c].center_lon_deg);
        if (d < circles[c].radius_m) {
            return true;
        }
    }
    return false;
}

// Compute exact spherical forbidden parameter interval [t_lo, t_hi] subset of [0, 1] where
// great-circle segment Q(t)/|Q(t)| (Q(t) = A + t*(B - A) on unit sphere) lies inside spherical cap C.
// Exact across all latitudes (including poles) and across the ±180° antimeridian.
bool segment_circle_forbidden_interval(
    const tv_rec_gps_fix_t& a,
    const tv_rec_gps_fix_t& b,
    const tv_rec_circle_t& c,
    double& out_lo,
    double& out_hi
) noexcept {
    const double theta = c.radius_m / kEarthRadiusMeters;
    if (theta >= kPi) {
        out_lo = 0.0;
        out_hi = 1.0;
        return true;
    }

    const Vec3 va = latlon_to_unit_vec(a.lat_deg, a.lon_deg);
    const Vec3 vb = latlon_to_unit_vec(b.lat_deg, b.lon_deg);
    const Vec3 vc = latlon_to_unit_vec(c.center_lat_deg, c.center_lon_deg);
    const Vec3 d = sub3(vb, va);

    const double cos_r = std::cos(theta);
    const double p0 = dot3(va, vc);
    const double dp = dot3(d, vc);
    const double dd = dot3(d, d);
    const double ad = dot3(va, d);

    auto inside_at = [&](double t) noexcept -> bool {
        const Vec3 q = add3(va, scale3(d, t));
        const double q2 = dot3(q, q);
        if (q2 <= 1e-18) {
            return false;
        }
        const double dot_qc = dot3(q, vc);
        return (dot_qc / std::sqrt(q2)) > cos_r;
    };

    if (dd <= 1e-18) {
        if (p0 > cos_r) {
            out_lo = 0.0;
            out_hi = 1.0;
            return true;
        }
        return false;
    }

    // Solve (p0 + t*dp)^2 = cos^2(theta) * (1 + 2*t*ad + t^2*dd)
    const double k2 = cos_r * cos_r;
    const double qa = dp * dp - k2 * dd;
    const double qb = 2.0 * (p0 * dp - k2 * ad);
    const double qc = p0 * p0 - k2;

    std::array<double, 6> splits{};
    size_t nsplits = 0u;
    splits[nsplits++] = 0.0;
    splits[nsplits++] = 1.0;

    auto add_split = [&](double t) noexcept {
        if (nsplits < splits.size() && std::isfinite(t) && t > kParamEps && t < 1.0 - kParamEps) {
            splits[nsplits++] = t;
        }
    };

    // Half-space sign flip boundary dot(Q(t), C) = 0 (guards antipodal branch of squared equation)
    if (std::fabs(dp) > 1e-15) {
        add_split(-p0 / dp);
    }

    if (std::fabs(qa) <= 1e-15) {
        if (std::fabs(qb) > 1e-15) {
            add_split(-qc / qb);
        }
    } else {
        const double disc = qb * qb - 4.0 * qa * qc;
        if (disc >= 0.0) {
            const double sd = std::sqrt(disc);
            add_split((-qb - sd) / (2.0 * qa));
            add_split((-qb + sd) / (2.0 * qa));
        }
    }

    for (size_t i = 1u; i < nsplits; ++i) {
        const double key = splits[i];
        size_t j = i;
        while (j > 0u && splits[j - 1u] > key) {
            splits[j] = splits[j - 1u];
            --j;
        }
        splits[j] = key;
    }

    bool found = false;
    double lo = 1.0;
    double hi = 0.0;
    for (size_t i = 0u; i + 1u < nsplits; ++i) {
        const double s0 = splits[i];
        const double s1 = splits[i + 1];
        if (s1 - s0 <= kParamEps) {
            continue;
        }
        if (inside_at(0.5 * (s0 + s1))) {
            if (!found) {
                lo = s0;
                found = true;
            }
            hi = s1;
        }
    }

    if (!found || hi <= lo + kParamEps) {
        return false;
    }
    out_lo = lo;
    out_hi = hi;
    return true;
}

struct ClippedRun {
    std::vector<tv_rec_gps_fix_t> pts;
    bool cut_at_start = false;
    bool cut_at_end = false;
};

bool trim_run_from_start(std::vector<tv_rec_gps_fix_t>& pts, double trim_m) {
    if (trim_m <= 0.0) {
        return !pts.empty();
    }
    if (pts.size() < 2u) {
        pts.clear();
        return false;
    }

    double remaining = trim_m;
    size_t idx = 0u;
    while (idx + 1u < pts.size()) {
        const double seg_len = haversine_distance_m(
            pts[idx].lat_deg, pts[idx].lon_deg, pts[idx + 1u].lat_deg, pts[idx + 1u].lon_deg);
        if (seg_len <= 1e-9) {
            ++idx;
            continue;
        }
        if (remaining < seg_len) {
            const double t = remaining / seg_len;
            const tv_rec_gps_fix_t new_start = lerp_fix(pts[idx], pts[idx + 1u], t);
            std::vector<tv_rec_gps_fix_t> next;
            next.reserve(pts.size() - idx);
            next.push_back(new_start);
            next.insert(next.end(), pts.begin() + static_cast<std::ptrdiff_t>(idx + 1u), pts.end());
            pts = std::move(next);
            return pts.size() >= 2u;
        }
        remaining -= seg_len;
        ++idx;
    }
    pts.clear();
    return false;
}

bool trim_run_from_end(std::vector<tv_rec_gps_fix_t>& pts, double trim_m) {
    if (trim_m <= 0.0) {
        return !pts.empty();
    }
    if (pts.size() < 2u) {
        pts.clear();
        return false;
    }

    double remaining = trim_m;
    size_t idx = pts.size() - 1u;
    while (idx > 0u) {
        const double seg_len = haversine_distance_m(
            pts[idx - 1u].lat_deg, pts[idx - 1u].lon_deg, pts[idx].lat_deg, pts[idx].lon_deg);
        if (seg_len <= 1e-9) {
            --idx;
            continue;
        }
        if (remaining < seg_len) {
            const double t = 1.0 - (remaining / seg_len);
            const tv_rec_gps_fix_t new_end = lerp_fix(pts[idx - 1u], pts[idx], t);
            pts.resize(idx + 1u);
            pts[idx] = new_end;
            return pts.size() >= 2u;
        }
        remaining -= seg_len;
        --idx;
    }
    pts.clear();
    return false;
}

} // namespace

} // namespace traverse::rec::detail

extern "C" {

TV_REC_API tv_rec_status_t tv_rec_clip_circles(
    const tv_rec_gps_fix_t* points,
    size_t point_count,
    const tv_rec_circle_t* circles,
    size_t circle_count,
    const tv_rec_clip_config_t* config,
    tv_rec_clipped_track_t* out_clipped
) {
    if (out_clipped == nullptr) {
        return TV_REC_ERR_INVALID_ARG;
    }
    std::memset(out_clipped, 0, sizeof(*out_clipped));

    if ((point_count > 0u && points == nullptr) || (circle_count > 0u && circles == nullptr)) {
        return TV_REC_ERR_INVALID_ARG;
    }

    uint64_t seed = 0ull;
    double min_trim_m = traverse::rec::detail::kDefaultMinTrimM;
    double max_trim_m = traverse::rec::detail::kDefaultMaxTrimM;
    if (config != nullptr) {
        seed = config->seed;
        if (config->min_trim_m != 0.0 || config->max_trim_m != 0.0) {
            if (!std::isfinite(config->min_trim_m) || !std::isfinite(config->max_trim_m) ||
                config->min_trim_m < 0.0 || config->max_trim_m < config->min_trim_m) {
                return TV_REC_ERR_INVALID_ARG;
            }
            min_trim_m = config->min_trim_m;
            max_trim_m = config->max_trim_m;
        }
    }

    for (size_t i = 0; i < point_count; ++i) {
        if (!traverse::rec::detail::is_valid_lat_lon(points[i].lat_deg, points[i].lon_deg)) {
            return TV_REC_ERR_INVALID_ARG;
        }
    }
    for (size_t c = 0; c < circle_count; ++c) {
        if (!traverse::rec::detail::is_valid_lat_lon(circles[c].center_lat_deg,
                                                     circles[c].center_lon_deg) ||
            !std::isfinite(circles[c].radius_m) || circles[c].radius_m <= 0.0) {
            return TV_REC_ERR_INVALID_ARG;
        }
    }

    const double applied_trim_m =
        traverse::rec::detail::deterministic_trim_distance_m(seed, min_trim_m, max_trim_m);
    out_clipped->applied_trim_m = applied_trim_m;

    if (point_count == 0u) {
        return TV_REC_OK;
    }

    try {
        std::vector<traverse::rec::detail::ClippedRun> runs;

        // Process input segment-by-segment (grouped by points[i].segment_index)
        size_t seg_start = 0u;
        while (seg_start < point_count) {
            const uint32_t in_seg_id = points[seg_start].segment_index;
            size_t seg_end = seg_start + 1u;
            while (seg_end < point_count && points[seg_end].segment_index == in_seg_id) {
                ++seg_end;
            }

            if (circle_count == 0u) {
                traverse::rec::detail::ClippedRun run{};
                run.pts.assign(points + seg_start, points + seg_end);
                runs.push_back(std::move(run));
            } else if (seg_end - seg_start == 1u) {
                if (!traverse::rec::detail::point_inside_any_circle(
                        points[seg_start], circles, circle_count)) {
                    traverse::rec::detail::ClippedRun run{};
                    run.pts.push_back(points[seg_start]);
                    runs.push_back(std::move(run));
                }
            } else {
                traverse::rec::detail::ClippedRun active{};
                bool has_active = false;
                bool prev_ended_inside_circle = false;

                auto flush_active = [&]() {
                    if (has_active && !active.pts.empty()) {
                        runs.push_back(std::move(active));
                    }
                    active = traverse::rec::detail::ClippedRun{};
                    has_active = false;
                };

                std::vector<std::pair<double, double>> forbidden;
                forbidden.reserve(circle_count);

                for (size_t i = seg_start; i + 1u < seg_end; ++i) {
                    const auto& p0 = points[i];
                    const auto& p1 = points[i + 1u];

                    forbidden.clear();
                    for (size_t c = 0; c < circle_count; ++c) {
                        double lo = 0.0;
                        double hi = 0.0;
                        if (traverse::rec::detail::segment_circle_forbidden_interval(
                                p0, p1, circles[c], lo, hi)) {
                            forbidden.emplace_back(lo, hi);
                        }
                    }

                    if (forbidden.empty()) {
                        if (!has_active) {
                            has_active = true;
                            active.cut_at_start = prev_ended_inside_circle;
                            active.pts.push_back(p0);
                        }
                        active.pts.push_back(p1);
                        prev_ended_inside_circle = false;
                        continue;
                    }

                    // Sort and merge overlapping forbidden intervals
                    std::sort(forbidden.begin(), forbidden.end());
                    std::vector<std::pair<double, double>> merged;
                    for (const auto& iv : forbidden) {
                        if (merged.empty() || iv.first > merged.back().second + traverse::rec::detail::kParamEps) {
                            merged.push_back(iv);
                        } else if (iv.second > merged.back().second) {
                            merged.back().second = iv.second;
                        }
                    }

                    // Compute outside complement intervals within [0, 1]
                    double cursor = 0.0;
                    for (const auto& iv : merged) {
                        if (iv.first > cursor + traverse::rec::detail::kParamEps) {
                            const bool starts_at_zero = (cursor <= traverse::rec::detail::kParamEps);
                            const auto start_pt = starts_at_zero
                                                      ? p0
                                                      : traverse::rec::detail::lerp_fix(p0, p1, cursor);
                            const auto end_pt = traverse::rec::detail::lerp_fix(p0, p1, iv.first);

                            if (starts_at_zero && has_active) {
                                active.pts.push_back(end_pt);
                            } else {
                                flush_active();
                                has_active = true;
                                active.cut_at_start = !starts_at_zero || prev_ended_inside_circle;
                                active.pts.push_back(start_pt);
                                active.pts.push_back(end_pt);
                            }
                            active.cut_at_end = true;
                            flush_active();
                        } else {
                            // Segment starts inside or immediately enters circle -> flush prior run as cut_at_end
                            if (has_active) {
                                active.cut_at_end = true;
                                flush_active();
                            }
                        }
                        cursor = std::max(cursor, iv.second);
                    }

                    if (cursor < 1.0 - traverse::rec::detail::kParamEps) {
                        const auto exit_pt = traverse::rec::detail::lerp_fix(p0, p1, cursor);
                        flush_active();
                        has_active = true;
                        active.cut_at_start = true;
                        active.pts.push_back(exit_pt);
                        active.pts.push_back(p1);
                        prev_ended_inside_circle = false;
                    } else {
                        prev_ended_inside_circle = true;
                    }
                }

                flush_active();
            }

            seg_start = seg_end;
        }

        // Apply deterministic extra arc-length trim (e.g. 50..150 m) on every circle-cut boundary
        std::vector<tv_rec_gps_fix_t> final_points;
        uint32_t out_seg_id = 0u;
        for (auto& run : runs) {
            if (run.cut_at_start) {
                if (!traverse::rec::detail::trim_run_from_start(run.pts, applied_trim_m)) {
                    continue;
                }
            }
            if (run.cut_at_end) {
                if (!traverse::rec::detail::trim_run_from_end(run.pts, applied_trim_m)) {
                    continue;
                }
            }
            if (run.pts.empty()) {
                continue;
            }
            for (auto& pt : run.pts) {
                pt.segment_index = out_seg_id;
                final_points.push_back(pt);
            }
            ++out_seg_id;
        }

        if (!final_points.empty()) {
            auto* arr = static_cast<tv_rec_gps_fix_t*>(
                std::calloc(final_points.size(), sizeof(tv_rec_gps_fix_t)));
            if (arr == nullptr) {
                return TV_REC_ERR_OUT_OF_MEMORY;
            }
            std::memcpy(arr, final_points.data(), final_points.size() * sizeof(tv_rec_gps_fix_t));
            out_clipped->points = arr;
            out_clipped->point_count = final_points.size();
        }
        out_clipped->segment_count = out_seg_id;
        TV_REC_LOG_EMIT(
            TV_REC_LOG_CH_CLIP,
            TV_REC_LOG_INFO,
            TV_REC_EV_CLIP_APPLIED,
            static_cast<int32_t>(TV_REC_OK),
            traverse::rec::detail::kv_u64(TV_REC_KEY_CIRCLE_COUNT, circle_count),
            traverse::rec::detail::kv_u64(TV_REC_KEY_POINT_COUNT, out_clipped->point_count),
            traverse::rec::detail::kv_u64(TV_REC_KEY_SEG_COUNT, out_seg_id),
            traverse::rec::detail::kv_f64(TV_REC_KEY_TRIM_M, applied_trim_m, TV_REC_SENS_GEO));
        return TV_REC_OK;
    } catch (const std::bad_alloc&) {
        return TV_REC_ERR_OUT_OF_MEMORY;
    } catch (...) {
        return TV_REC_ERR_CORRUPT_DATA;
    }
}

TV_REC_API void tv_rec_clipped_track_free(tv_rec_clipped_track_t* clipped) {
    if (clipped == nullptr) {
        return;
    }
    if (clipped->points != nullptr) {
        std::free(clipped->points);
    }
    std::memset(clipped, 0, sizeof(*clipped));
}

} // extern "C"
