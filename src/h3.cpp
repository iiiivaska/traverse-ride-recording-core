#include "rec_internal.h"
#include "h3api.h"
#include <algorithm>
#include <cstdlib>
#include <memory>

tv_rec_status_t tv_rec_lat_lng_to_cell(double lat, double lon, int res, uint64_t* cell) {
    if (!cell || !traverse::rec::detail::is_valid_lat_lon(lat, lon) || res < 0 || res > 15)
        return TV_REC_ERR_INVALID_ARG;
    LatLng point{degsToRads(lat), degsToRads(lon)};
    return latLngToCell(&point, res, cell) == E_SUCCESS ? TV_REC_OK : TV_REC_ERR_INVALID_ARG;
}

tv_rec_status_t tv_rec_cell_to_lat_lng(uint64_t cell, double* lat, double* lon) {
    LatLng center{};
    if (!lat || !lon || !isValidCell(cell) || cellToLatLng(cell, &center) != E_SUCCESS)
        return TV_REC_ERR_INVALID_ARG;
    *lat = radsToDegs(center.lat);
    *lon = radsToDegs(center.lng);
    return TV_REC_OK;
}

tv_rec_status_t tv_rec_cell_to_parent(uint64_t cell, int res, uint64_t* parent) {
    if (!parent || !isValidCell(cell) || res < 0 || res > getResolution(cell))
        return TV_REC_ERR_INVALID_ARG;
    return cellToParent(cell, res, parent) == E_SUCCESS ? TV_REC_OK : TV_REC_ERR_INVALID_ARG;
}

tv_rec_status_t tv_rec_grid_disk_k1(uint64_t origin_cell, uint64_t* out_cells,
                                    size_t out_capacity, size_t* out_count) {
    if (!out_cells || !out_count || out_capacity < 7u || !isValidCell(origin_cell))
        return TV_REC_ERR_INVALID_ARG;
    H3Index ring[7]{};
    if (gridDisk(origin_cell, 1, ring) != E_SUCCESS) return TV_REC_ERR_INVALID_ARG;
    size_t written = 0u;
    for (H3Index h : ring) {
        if (h != 0u) out_cells[written++] = h;
    }
    *out_count = written;
    return TV_REC_OK;
}

namespace {

struct CellPoint {
    double lat;
    double lon;
    uint64_t cell;
};

tv_rec_status_t append_path(const CellPoint& a, const CellPoint& b, int res,
                            std::vector<uint64_t>& cells, unsigned depth = 0) {
    if (a.cell == b.cell) return TV_REC_OK;
    int64_t length = 0;
    if (gridPathCellsSize(a.cell, b.cell, &length) == E_SUCCESS && length >= 2) {
        const auto offset = cells.size();
        cells.resize(offset + static_cast<size_t>(length) - 1);
        // H3 writes both endpoints; the previous cell already occupies offset - 1.
        if (gridPathCells(a.cell, b.cell, cells.data() + offset - 1) == E_SUCCESS) return TV_REC_OK;
        cells.resize(offset);
        cells.back() = a.cell;
    }

    // H3 local IJ paths can fail across pentagon distortion. Split the short arc on the sphere.
    int neighbors = 0;
    if (areNeighborCells(a.cell, b.cell, &neighbors) == E_SUCCESS && neighbors) {
        cells.push_back(b.cell);
        return TV_REC_OK;
    }
    if (depth == 20) return TV_REC_ERR_INVALID_ARG;
    const auto lat_a = degsToRads(a.lat), lat_b = degsToRads(b.lat);
    const auto lon_a = degsToRads(a.lon), lon_b = degsToRads(b.lon);
    const double x = std::cos(lat_a) * std::cos(lon_a) + std::cos(lat_b) * std::cos(lon_b);
    const double y = std::cos(lat_a) * std::sin(lon_a) + std::cos(lat_b) * std::sin(lon_b);
    CellPoint mid{radsToDegs(std::atan2(std::sin(lat_a) + std::sin(lat_b), std::hypot(x, y))),
                  radsToDegs(std::atan2(y, x)), 0};
    auto status = tv_rec_lat_lng_to_cell(mid.lat, mid.lon, res, &mid.cell);
    if (status == TV_REC_OK) status = append_path(a, mid, res, cells, depth + 1);
    if (status == TV_REC_OK) status = append_path(mid, b, res, cells, depth + 1);
    return status;
}
}

tv_rec_status_t traverse::rec::detail::classified_track_cells(const tv_rec_gps_fix_t* fixes, size_t count,
    int res, bool confirmed_descent, tv_rec_elevation_fn elevation_fn, void* elevation_ctx,
    uint64_t** output, size_t* size) {
    if (!output || !size) return TV_REC_ERR_INVALID_ARG;
    *output = nullptr;
    *size = 0;
    if (res < 0 || res > 15) return TV_REC_ERR_INVALID_ARG;
    if (!fixes) return TV_REC_ERR_INVALID_ARG;
    if (count == 0u) return TV_REC_OK;
    tv_rec_anticheat_result_t result{};
    const auto status = tv_rec_classify_segments(fixes, count, elevation_fn, elevation_ctx, &result);
    if (status != TV_REC_OK) return status;
    std::unique_ptr<tv_rec_anticheat_result_t, decltype(&tv_rec_anticheat_result_free)>
        cleanup(&result, tv_rec_anticheat_result_free);
    try {
        std::vector<uint64_t> cells;
        for (size_t s = 0; s < result.segment_count; ++s) {
            const auto& segment = result.segments[s];
            const bool observed_only = segment.classification == TV_REC_SEG_UNVERIFIED_NO_TIMESTAMP;
            const bool restored = confirmed_descent && segment.classification == TV_REC_SEG_SUSPECTED_MOTORIZED;
            if (!observed_only && !restored && segment.classification != TV_REC_SEG_CLEAN &&
                segment.classification != TV_REC_SEG_INTERPOLATED_GAP) continue;
            CellPoint previous{};
            for (size_t i = segment.start_index; i < segment.end_index; ++i) {
                if (result.point_discarded[i]) continue;
                CellPoint next{fixes[i].lat_deg, fixes[i].lon_deg, 0};
                auto converted = tv_rec_lat_lng_to_cell(next.lat, next.lon, res, &next.cell);
                if (converted != TV_REC_OK) return converted;
                if (observed_only || previous.cell == 0) {
                    if (cells.empty() || cells.back() != next.cell) cells.push_back(next.cell);
                } else {
                    converted = append_path(previous, next, res, cells);
                    if (converted != TV_REC_OK) return converted;
                }
                previous = next;
            }
        }
        if (cells.empty()) return TV_REC_OK;
        std::sort(cells.begin(), cells.end());
        cells.erase(std::unique(cells.begin(), cells.end()), cells.end());
        auto* owned = static_cast<uint64_t*>(std::malloc(cells.size() * sizeof(uint64_t)));
        if (!owned) return TV_REC_ERR_OUT_OF_MEMORY;
        std::copy(cells.begin(), cells.end(), owned);
        *output = owned;
        *size = cells.size();
        return TV_REC_OK;
    } catch (const std::exception&) {
        return TV_REC_ERR_OUT_OF_MEMORY;
    }
}

tv_rec_status_t tv_rec_track_to_cells(const tv_rec_gps_fix_t* fixes, size_t count, int res,
                                      uint64_t** output, size_t* size) {
    return traverse::rec::detail::classified_track_cells(
        fixes, count, res, false, nullptr, nullptr, output, size);
}

tv_rec_status_t tv_rec_track_to_cells_with_elevation(
    const tv_rec_gps_fix_t* fixes,
    size_t count,
    int res,
    int confirmed_descent,
    tv_rec_elevation_fn elevation_fn,
    void* elevation_ctx,
    uint64_t** output,
    size_t* size
) {
    return traverse::rec::detail::classified_track_cells(
        fixes, count, res, confirmed_descent == 1, elevation_fn, elevation_ctx, output, size);
}
