#include "rec_internal.h"
#include "tv_rec_core.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <new>
#include <vector>

namespace traverse::rec::detail {

namespace {

constexpr float kMaxHorizontalAccuracyM = 40.0f;
constexpr double kStationaryClusterRadiusM = 15.0;
constexpr double kStationarySpeedMps = 0.5;
constexpr double kFlatUphillSuspectSpeedKmh = 45.5; // > 45 km/h (pedal-assist <= 45 km/h stays clean)
constexpr double kDownhillSafeGradePct = -3.0;      // < -3% DEM grade allows fast descents
constexpr int64_t kSustainedMotorizedMs = 25000LL;  // > 25 s flat/uphill triggers motorized
constexpr double kExtremeSpeedAnywhereKmh = 75.0;   // > 75 km/h anywhere triggers motorized
constexpr double kTeleportMaxSpeedKmh = 90.0;       // > 90 km/h breaks segment
constexpr double kTeleportMaxJumpM = 300.0;         // > 300 m breaks segment
constexpr double kInterpMinGapSec = 5.0;
constexpr double kInterpMaxSpeedKmh = 45.0;

struct ClassifiedEdge {
    size_t from_idx;
    size_t to_idx;
    uint32_t output_segment_id;
    tv_rec_segment_class_t classification;
    double speed_kmh;
    double grade_pct;
    double distance_m;
    int64_t duration_ms;
    uint8_t needs_interpolation;
};

double query_dem_grade_pct(
    const tv_rec_gps_fix_t& a,
    const tv_rec_gps_fix_t& b,
    double dist_m,
    tv_rec_elevation_fn elevation_fn,
    void* elevation_ctx
) noexcept {
    if (elevation_fn == nullptr || dist_m < 1.0) {
        return 0.0;
    }
    double elev_a = 0.0;
    double elev_b = 0.0;
    if (elevation_fn(a.lat_deg, a.lon_deg, elevation_ctx, &elev_a) == 0 ||
        elevation_fn(b.lat_deg, b.lon_deg, elevation_ctx, &elev_b) == 0) {
        return 0.0;
    }
    if (!std::isfinite(elev_a) || !std::isfinite(elev_b)) {
        return 0.0;
    }
    return ((elev_b - elev_a) / dist_m) * 100.0;
}

} // namespace

} // namespace traverse::rec::detail

extern "C" {

TV_REC_API tv_rec_status_t tv_rec_classify_segments(
    const tv_rec_gps_fix_t* fixes,
    size_t fix_count,
    tv_rec_elevation_fn elevation_fn,
    void* elevation_ctx,
    tv_rec_anticheat_result_t* out_result
) {
    if (out_result == nullptr) {
        return TV_REC_ERR_INVALID_ARG;
    }
    std::memset(out_result, 0, sizeof(*out_result));

    if (fix_count == 0u) {
        return TV_REC_OK;
    }
    if (fixes == nullptr) {
        return TV_REC_ERR_INVALID_ARG;
    }

    for (size_t i = 0; i < fix_count; ++i) {
        if (!traverse::rec::detail::is_valid_lat_lon(fixes[i].lat_deg, fixes[i].lon_deg)) {
            return TV_REC_ERR_INVALID_ARG;
        }
    }

    try {
        std::vector<uint8_t> discarded(fix_count, 0u);
        std::vector<size_t> accepted;
        accepted.reserve(fix_count);
        uint32_t drift_count = 0u;

        bool has_anchor = false;
        size_t anchor_idx = 0u;

        for (size_t i = 0; i < fix_count; ++i) {
            const auto& f = fixes[i];
            if (std::isfinite(f.horizontal_accuracy_m) &&
                f.horizontal_accuracy_m > traverse::rec::detail::kMaxHorizontalAccuracyM) {
                discarded[i] = 1u;
                ++drift_count;
                continue;
            }

            if (has_anchor && f.segment_index == fixes[anchor_idx].segment_index) {
                if (f.timestamp_ms != 0LL && f.timestamp_ms == fixes[anchor_idx].timestamp_ms) {
                    discarded[i] = 1u;
                    ++drift_count;
                    continue;
                }
                const double d_anchor = traverse::rec::detail::haversine_distance_m(
                    fixes[anchor_idx].lat_deg, fixes[anchor_idx].lon_deg, f.lat_deg, f.lon_deg);
                const bool has_pos_dt = f.timestamp_ms > fixes[anchor_idx].timestamp_ms;
                const double dt_anchor_s =
                    has_pos_dt
                        ? static_cast<double>(static_cast<uint64_t>(f.timestamp_ms) -
                                              static_cast<uint64_t>(fixes[anchor_idx].timestamp_ms)) /
                              1000.0
                        : 0.0;
                const double implied_mps = has_pos_dt ? (d_anchor / dt_anchor_s) : 0.0;
                const bool reported_still =
                    !std::isfinite(f.speed_mps) ||
                    static_cast<double>(f.speed_mps) < traverse::rec::detail::kStationarySpeedMps;
                if (d_anchor < traverse::rec::detail::kStationaryClusterRadiusM &&
                    implied_mps < traverse::rec::detail::kStationarySpeedMps &&
                    reported_still) {
                    discarded[i] = 1u;
                    ++drift_count;
                    continue;
                }
            }

            has_anchor = true;
            anchor_idx = i;
            accepted.push_back(i);
        }

        std::vector<tv_rec_classified_segment_t> segments;
        uint32_t motorized_count = 0u;
        uint32_t teleport_count = 0u;
        uint32_t interp_count = 0u;
        uint32_t current_out_seg = 0u;

        // Partition accepted points into contiguous input segments (preserving single-point segments
        // and explicit downtime/OEM-kill breaks).
        size_t run_start = 0u;
        while (run_start < accepted.size()) {
            size_t run_end = run_start + 1u;
            while (run_end < accepted.size()) {
                const auto& prev_f = fixes[accepted[run_end - 1u]];
                const auto& curr_f = fixes[accepted[run_end]];
                if (curr_f.segment_index != prev_f.segment_index ||
                    curr_f.timestamp_ms < prev_f.timestamp_ms) {
                    break;
                }
                ++run_end;
            }

            std::vector<traverse::rec::detail::ClassifiedEdge> edges;
            edges.reserve(run_end - run_start);

            bool in_suspect_run = false;
            bool suspect_promoted = false;
            size_t suspect_start_edge = 0u;
            int64_t suspect_accum_ms = 0;

            auto reset_suspect = [&]() {
                in_suspect_run = false;
                suspect_promoted = false;
                suspect_start_edge = 0u;
                suspect_accum_ms = 0;
            };

            for (size_t k = run_start + 1u; k < run_end; ++k) {
                const size_t idx_a = accepted[k - 1u];
                const size_t idx_b = accepted[k];
                const auto& a = fixes[idx_a];
                const auto& b = fixes[idx_b];

                // Handle timeless trackpoints (timestamp_ms == 0 in GPX/TCX imports without <time>):
                // preserve geometric distance and teleport breaks while explicitly marking speed
                // unverified rather than falsely classifying as CLEAN or dropping distance.
                if (a.timestamp_ms == 0LL || b.timestamp_ms == 0LL) {
                    reset_suspect();
                    const double dist_m = traverse::rec::detail::haversine_distance_m(
                        a.lat_deg, a.lon_deg, b.lat_deg, b.lon_deg);
                    const double grade_pct = traverse::rec::detail::query_dem_grade_pct(
                        a, b, dist_m, elevation_fn, elevation_ctx);
                    if (dist_m > traverse::rec::detail::kTeleportMaxJumpM) {
                        ++current_out_seg;
                        edges.push_back(traverse::rec::detail::ClassifiedEdge{
                            idx_a,
                            idx_b,
                            current_out_seg,
                            TV_REC_SEG_BREAK_TELEPORT,
                            0.0,
                            grade_pct,
                            dist_m,
                            0LL,
                            0u,
                        });
                        ++current_out_seg;
                    } else {
                        edges.push_back(traverse::rec::detail::ClassifiedEdge{
                            idx_a,
                            idx_b,
                            current_out_seg,
                            TV_REC_SEG_UNVERIFIED_NO_TIMESTAMP,
                            0.0,
                            grade_pct,
                            dist_m,
                            0LL,
                            0u,
                        });
                    }
                    continue;
                }
                if (b.timestamp_ms == a.timestamp_ms) {
                    continue; // Ignore duplicate-timestamp fix without breaking segment
                }
                const uint64_t dt_u64 =
                    static_cast<uint64_t>(b.timestamp_ms) - static_cast<uint64_t>(a.timestamp_ms);
                const int64_t dt_ms =
                    (dt_u64 > static_cast<uint64_t>(INT64_MAX)) ? INT64_MAX : static_cast<int64_t>(dt_u64);

                const double dt_s = static_cast<double>(dt_ms) / 1000.0;
                const double dist_m = traverse::rec::detail::haversine_distance_m(
                    a.lat_deg, a.lon_deg, b.lat_deg, b.lon_deg);
                const double speed_kmh = (dist_m / dt_s) * 3.6;
                const double grade_pct = traverse::rec::detail::query_dem_grade_pct(
                    a, b, dist_m, elevation_fn, elevation_ctx);

                // Rule 1: Jumps > 300 m or > 90 km/h break segment without interpolation
                if (dist_m > traverse::rec::detail::kTeleportMaxJumpM ||
                    speed_kmh > traverse::rec::detail::kTeleportMaxSpeedKmh) {
                    reset_suspect();
                    ++current_out_seg;
                    edges.push_back(traverse::rec::detail::ClassifiedEdge{
                        idx_a,
                        idx_b,
                        current_out_seg,
                        TV_REC_SEG_BREAK_TELEPORT,
                        speed_kmh,
                        grade_pct,
                        dist_m,
                        dt_ms,
                        0u,
                    });
                    ++current_out_seg;
                    continue;
                }

                // Rule 2: Short gap (< 300 m at <= 45 km/h over > 5 s dropout) -> mark for interpolation
                if (dt_s > traverse::rec::detail::kInterpMinGapSec &&
                    dist_m >= traverse::rec::detail::kStationaryClusterRadiusM &&
                    dist_m < traverse::rec::detail::kTeleportMaxJumpM &&
                    speed_kmh <= traverse::rec::detail::kInterpMaxSpeedKmh) {
                    reset_suspect();
                    edges.push_back(traverse::rec::detail::ClassifiedEdge{
                        idx_a,
                        idx_b,
                        current_out_seg,
                        TV_REC_SEG_INTERPOLATED_GAP,
                        speed_kmh,
                        grade_pct,
                        dist_m,
                        dt_ms,
                        1u,
                    });
                    continue;
                }

                // Rule 3: Extreme speed > 75 km/h anywhere -> immediate suspected motorized
                if (speed_kmh > traverse::rec::detail::kExtremeSpeedAnywhereKmh) {
                    reset_suspect();
                    edges.push_back(traverse::rec::detail::ClassifiedEdge{
                        idx_a,
                        idx_b,
                        current_out_seg,
                        TV_REC_SEG_SUSPECTED_MOTORIZED,
                        speed_kmh,
                        grade_pct,
                        dist_m,
                        dt_ms,
                        0u,
                    });
                    continue;
                }

                // Rule 4: Flat/uphill (grade >= -3%) speed > 45.5 km/h sustained > 25 s
                const bool is_fast_non_descent =
                    (speed_kmh > traverse::rec::detail::kFlatUphillSuspectSpeedKmh) &&
                    (grade_pct >= traverse::rec::detail::kDownhillSafeGradePct);

                tv_rec_segment_class_t edge_cls = TV_REC_SEG_CLEAN;
                if (is_fast_non_descent) {
                    if (!in_suspect_run) {
                        in_suspect_run = true;
                        suspect_start_edge = edges.size();
                        suspect_accum_ms = 0;
                    }
                    suspect_accum_ms += dt_ms;
                    if (suspect_accum_ms > traverse::rec::detail::kSustainedMotorizedMs) {
                        edge_cls = TV_REC_SEG_SUSPECTED_MOTORIZED;
                        if (!suspect_promoted) {
                            for (size_t e = suspect_start_edge; e < edges.size(); ++e) {
                                edges[e].classification = TV_REC_SEG_SUSPECTED_MOTORIZED;
                            }
                            suspect_promoted = true;
                        }
                    }
                } else {
                    reset_suspect();
                }

                edges.push_back(traverse::rec::detail::ClassifiedEdge{
                    idx_a,
                    idx_b,
                    current_out_seg,
                    edge_cls,
                    speed_kmh,
                    grade_pct,
                    dist_m,
                    dt_ms,
                    0u,
                });
            }

            if (edges.empty()) {
                // Single-point (or duplicate-timestamp) segment preserved with its own segment id
                tv_rec_classified_segment_t single{};
                single.start_index = accepted[run_start];
                single.end_index = accepted[run_end - 1u] + 1u;
                single.output_segment_id = current_out_seg;
                single.classification = TV_REC_SEG_CLEAN;
                segments.push_back(single);
            } else {
                size_t e = 0u;
                while (e < edges.size()) {
                    const uint32_t seg_id = edges[e].output_segment_id;
                    const tv_rec_segment_class_t cls = edges[e].classification;
                    size_t end_e = e + 1u;
                    while (end_e < edges.size() &&
                           edges[end_e].output_segment_id == seg_id &&
                           edges[end_e].classification == cls &&
                           cls != TV_REC_SEG_BREAK_TELEPORT &&
                           cls != TV_REC_SEG_INTERPOLATED_GAP) {
                        ++end_e;
                    }

                    tv_rec_classified_segment_t seg{};
                    seg.start_index = edges[e].from_idx;
                    seg.end_index = edges[end_e - 1u].to_idx + 1u;
                    seg.output_segment_id = seg_id;
                    seg.classification = cls;
                    seg.needs_interpolation = (cls == TV_REC_SEG_INTERPOLATED_GAP) ? 1u : 0u;

                    double total_dist = 0.0;
                    double weighted_grade = 0.0;
                    double max_spd = 0.0;
                    int64_t total_ms = 0;

                    for (size_t j = e; j < end_e; ++j) {
                        total_dist += edges[j].distance_m;
                        weighted_grade += edges[j].grade_pct * edges[j].distance_m;
                        if (edges[j].speed_kmh > max_spd) {
                            max_spd = edges[j].speed_kmh;
                        }
                        total_ms += edges[j].duration_ms;
                    }

                    seg.distance_m = total_dist;
                    seg.avg_grade_pct = (total_dist > 0.0) ? (weighted_grade / total_dist) : 0.0;
                    seg.max_speed_kmh = max_spd;
                    seg.duration_ms = total_ms;

                    if (cls == TV_REC_SEG_SUSPECTED_MOTORIZED) {
                        ++motorized_count;
                    } else if (cls == TV_REC_SEG_BREAK_TELEPORT) {
                        ++teleport_count;
                    } else if (cls == TV_REC_SEG_INTERPOLATED_GAP) {
                        ++interp_count;
                    }

                    segments.push_back(seg);
                    e = end_e;
                }
            }

            ++current_out_seg;
            run_start = run_end;
        }

        auto* discarded_out = static_cast<uint8_t*>(std::calloc(fix_count, sizeof(uint8_t)));
        if (discarded_out == nullptr) {
            return TV_REC_ERR_OUT_OF_MEMORY;
        }
        std::memcpy(discarded_out, discarded.data(), fix_count);

        tv_rec_classified_segment_t* segs_out = nullptr;
        if (!segments.empty()) {
            segs_out = static_cast<tv_rec_classified_segment_t*>(
                std::calloc(segments.size(), sizeof(tv_rec_classified_segment_t)));
            if (segs_out == nullptr) {
                std::free(discarded_out);
                return TV_REC_ERR_OUT_OF_MEMORY;
            }
            std::memcpy(segs_out, segments.data(),
                        segments.size() * sizeof(tv_rec_classified_segment_t));
        }

        out_result->segments = segs_out;
        out_result->segment_count = segments.size();
        out_result->point_discarded = discarded_out;
        out_result->point_count = fix_count;
        out_result->suspected_motorized_count = motorized_count;
        out_result->teleport_break_count = teleport_count;
        out_result->interpolation_gap_count = interp_count;
        out_result->drift_filtered_count = drift_count;
        if (motorized_count > 0u || teleport_count > 0u) {
            TV_REC_LOG_EMIT(
                TV_REC_LOG_CH_ANTICHEAT,
                TV_REC_LOG_WARN,
                TV_REC_EV_ANTICHEAT_ANOMALY,
                static_cast<int32_t>(TV_REC_OK),
                traverse::rec::detail::kv_u64(TV_REC_KEY_MOTORIZED_CNT, motorized_count),
                traverse::rec::detail::kv_u64(TV_REC_KEY_TELEPORT_CNT, teleport_count),
                traverse::rec::detail::kv_u64(TV_REC_KEY_DRIFT_CNT, drift_count),
                traverse::rec::detail::kv_u64(TV_REC_KEY_SEG_COUNT, segments.size()));
        } else {
            TV_REC_LOG_EMIT(
                TV_REC_LOG_CH_ANTICHEAT,
                TV_REC_LOG_DEBUG,
                TV_REC_EV_ANTICHEAT_SUMMARY,
                static_cast<int32_t>(TV_REC_OK),
                traverse::rec::detail::kv_u64(TV_REC_KEY_POINT_COUNT, fix_count),
                traverse::rec::detail::kv_u64(TV_REC_KEY_SEG_COUNT, segments.size()),
                traverse::rec::detail::kv_u64(TV_REC_KEY_DRIFT_CNT, drift_count));
        }
        return TV_REC_OK;
    } catch (const std::bad_alloc&) {
        return TV_REC_ERR_OUT_OF_MEMORY;
    } catch (...) {
        return TV_REC_ERR_CORRUPT_DATA;
    }
}

TV_REC_API void tv_rec_anticheat_result_free(tv_rec_anticheat_result_t* result) {
    if (result == nullptr) {
        return;
    }
    if (result->segments != nullptr) {
        std::free(result->segments);
    }
    if (result->point_discarded != nullptr) {
        std::free(result->point_discarded);
    }
    std::memset(result, 0, sizeof(*result));
}

} // extern "C"
