#include "tv_rec_core.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

#define CHECK(expr) do { if (!(expr)) { std::fprintf(stderr, "%s failed\n", #expr); std::abort(); } } while(false)

int main() {
    const double locations[][2] = {{55.7539, 37.6208}, {55.7298, 37.6014}, {55.7103, 37.5428}};
    uint64_t cell = 0, parent = 0, expected = 0;
    for (const auto& loc : locations) {
        CHECK(tv_rec_lat_lng_to_cell(loc[0], loc[1], 10, &cell) == TV_REC_OK);
        double lat, lon;
        CHECK(tv_rec_cell_to_lat_lng(cell, &lat, &lon) == TV_REC_OK);
        CHECK(std::hypot(lat-loc[0], (lon-loc[1])*std::cos(lat*0.017453293))*111320 < 70);
        for (int res : {6, 7}) {
            CHECK(tv_rec_cell_to_parent(cell, res, &parent) == TV_REC_OK);
            CHECK(tv_rec_lat_lng_to_cell(lat, lon, res, &expected) == TV_REC_OK);
            CHECK(parent == expected);
        }
    }
    CHECK(tv_rec_lat_lng_to_cell(NAN, 1, 10, &cell) == TV_REC_ERR_INVALID_ARG);
    CHECK(tv_rec_lat_lng_to_cell(0, INFINITY, 10, &cell) == TV_REC_ERR_INVALID_ARG);
    CHECK(tv_rec_cell_to_parent(0, 0, &parent) == TV_REC_ERR_INVALID_ARG);
    CHECK(tv_rec_cell_to_parent(cell, 11, &parent) == TV_REC_ERR_INVALID_ARG);
    tv_rec_gps_fix_t fixes[3]{};
    fixes[0].lat_deg = fixes[1].lat_deg = fixes[2].lat_deg = 55.7539;
    fixes[0].timestamp_ms = 1000;
    fixes[1].timestamp_ms = 21000;
    fixes[2].timestamp_ms = 22000;
    fixes[0].lon_deg = 37.62;
    fixes[1].lon_deg = 37.623;
    fixes[2].lon_deg = 38;
    uint64_t* cells = nullptr;
    size_t count = 0;
    CHECK(tv_rec_track_to_cells(fixes, 3, 10, &cells, &count) == TV_REC_OK);
    CHECK(count >= 2 && std::is_sorted(cells, cells + count));
    CHECK(std::adjacent_find(cells, cells+count) == cells+count);
    CHECK(tv_rec_lat_lng_to_cell(55.7539, 38, 10, &cell) == TV_REC_OK);
    CHECK(!std::binary_search(cells, cells+count, cell));
    tv_rec_cellset_free(cells);
    fixes[1].timestamp_ms = 9500; // 79 km/h between the same two public landmarks.
    CHECK(tv_rec_track_to_cells(fixes, 2, 10, &cells, &count) == TV_REC_OK);
    CHECK(count == 0 && cells == nullptr);
    fixes[1].horizontal_accuracy_m = 100;
    CHECK(tv_rec_track_to_cells(fixes, 2, 10, &cells, &count) == TV_REC_OK);
    CHECK(count == 1);
    tv_rec_cellset_free(cells);
    fixes[0].timestamp_ms = fixes[1].timestamp_ms = 0;
    fixes[1].horizontal_accuracy_m = 0;
    CHECK(tv_rec_track_to_cells(fixes, 2, 10, &cells, &count) == TV_REC_OK);
    CHECK(count == 2);
    tv_rec_cellset_free(cells);
    fixes[0].lon_deg = 37.6208;
    fixes[1].lat_deg = 55.754587686786145;
    fixes[1].lon_deg = 37.62368118019131;
    fixes[0].timestamp_ms = 1000;
    fixes[1].timestamp_ms = 21000;
    CHECK(tv_rec_track_to_cells(fixes, 2, 10, &cells, &count) == TV_REC_OK);
    const uint64_t expected_path[] = {0x8a11aa7abc87fff, 0x8a11aa7abc8ffff, 0x8a11aa7abca7fff};
    CHECK(count == 3 && std::equal(cells, cells + count, expected_path));
    tv_rec_cellset_free(cells);
    CHECK(tv_rec_track_to_cells(nullptr, 1, 10, &cells, &count) == TV_REC_ERR_INVALID_ARG);
    CHECK(tv_rec_lat_lng_to_cell(91, 0, 10, &cell) == TV_REC_ERR_INVALID_ARG);
    CHECK(tv_rec_lat_lng_to_cell(0, 181, 10, &cell) == TV_REC_ERR_INVALID_ARG);
    CHECK(tv_rec_lat_lng_to_cell(0, 0, 16, &cell) == TV_REC_ERR_INVALID_ARG);
    CHECK(tv_rec_lat_lng_to_cell(0, 0, 10, nullptr) == TV_REC_ERR_INVALID_ARG);

    uint64_t disk[7]{};
    size_t disk_count = 0;
    CHECK(tv_rec_lat_lng_to_cell(55.7539, 37.6208, 10, &cell) == TV_REC_OK);
    CHECK(tv_rec_grid_disk_k1(cell, disk, 7, &disk_count) == TV_REC_OK);
    CHECK(disk_count == 7 && disk[0] == cell);
    CHECK(tv_rec_grid_disk_k1(cell, disk, 6, &disk_count) == TV_REC_ERR_INVALID_ARG);
    CHECK(tv_rec_grid_disk_k1(0, disk, 7, &disk_count) == TV_REC_ERR_INVALID_ARG);

    // Fast 55 km/h track over 35 s: blocked without DEM / flat DEM, unlocked with -5% DEM descent.
    tv_rec_gps_fix_t descent[8]{};
    for (int i = 0; i < 8; ++i) {
        descent[i].timestamp_ms = 1000LL + i * 5000LL;
        descent[i].lat_deg = 55.70 + i * (76.4 / 111195.0);
        descent[i].lon_deg = 37.60;
        descent[i].horizontal_accuracy_m = 4.0f;
    }
    auto flat_dem = [](double, double, void*, double* out) -> int { *out = 150.0; return 1; };
    auto slope_dem = [](double lat, double, void*, double* out) -> int {
        *out = 300.0 - (lat - 55.70) * 111195.0 * 0.05;
        return 1;
    };
    CHECK(tv_rec_track_to_cells_with_elevation(descent, 8, 10, 0, flat_dem, nullptr, &cells, &count) == TV_REC_OK);
    CHECK(count == 0 && cells == nullptr);
    CHECK(tv_rec_track_to_cells_with_elevation(descent, 8, 10, 0, slope_dem, nullptr, &cells, &count) == TV_REC_OK);
    CHECK(count >= 4);
    tv_rec_cellset_free(cells);
    CHECK(tv_rec_track_to_cells_with_elevation(descent, 8, 10, 1, flat_dem, nullptr, &cells, &count) == TV_REC_OK);
    CHECK(count >= 4);
    tv_rec_cellset_free(cells);

    // (NULL, 0) parity between tv_rec_track_to_cells and tv_rec_track_to_cells_with_elevation
    CHECK(tv_rec_track_to_cells(nullptr, 0, 10, &cells, &count) == TV_REC_ERR_INVALID_ARG);
    CHECK(tv_rec_track_to_cells_with_elevation(nullptr, 0, 10, 0, nullptr, nullptr, &cells, &count) == TV_REC_ERR_INVALID_ARG);
    CHECK(tv_rec_track_to_cells(descent, 0, 10, &cells, &count) == TV_REC_OK && count == 0 && cells == nullptr);
    CHECK(tv_rec_track_to_cells_with_elevation(descent, 0, 10, 0, nullptr, nullptr, &cells, &count) == TV_REC_OK && count == 0 && cells == nullptr);

    // Timeless GPX (UNVERIFIED_NO_TIMESTAMP): unlocks only directly observed cells, never interpolates gaps, breaks >300m teleports.
    tv_rec_gps_fix_t timeless[3]{};
    timeless[0].lat_deg = 55.7539; timeless[0].lon_deg = 37.6208;
    timeless[1].lat_deg = 55.754587686786145; timeless[1].lon_deg = 37.62368118019131; // ~196m (3 hexes with gridPath, 2 observed)
    timeless[2].lat_deg = 55.7600; timeless[2].lon_deg = 37.6400; // > 1 km teleport
    CHECK(tv_rec_track_to_cells(timeless, 3, 10, &cells, &count) == TV_REC_OK);
    CHECK(count == 2);
    uint64_t tp_cell = 0;
    CHECK(tv_rec_lat_lng_to_cell(timeless[2].lat_deg, timeless[2].lon_deg, 10, &tp_cell) == TV_REC_OK);
    CHECK(!std::binary_search(cells, cells + count, tp_cell));
    tv_rec_cellset_free(cells);
}
