#include "tv_rec_core.h"
#include "tv_rec_mobile.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <fcntl.h>
#include <string>
#include <unistd.h>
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

int write_temp_fd(const uint8_t* data, size_t len) {
    char tmpl[] = "/tmp/tv_rec_parser_test_XXXXXX";
    int fd = ::mkstemp(tmpl);
    if (fd < 0) {
        return -1;
    }
    ::unlink(tmpl);
    size_t written = 0;
    while (written < len) {
        const ssize_t n = ::write(fd, data + written, len - written);
        if (n <= 0) {
            ::close(fd);
            return -1;
        }
        written += static_cast<size_t>(n);
    }
    return fd;
}

uint16_t calc_fit_crc16(const uint8_t* data, size_t len) {
    static constexpr uint16_t kTable[16] = {
        0x0000, 0xCC01, 0xD801, 0x1400, 0xF001, 0x3C00, 0x2800, 0xE401,
        0xA001, 0x6C00, 0x7800, 0xB401, 0x5000, 0x9C01, 0x8801, 0x4400,
    };
    uint16_t crc = 0;
    for (size_t i = 0; i < len; ++i) {
        uint16_t tmp = kTable[crc & 0x0F];
        crc = static_cast<uint16_t>((crc >> 4) & 0x0FFF);
        crc = static_cast<uint16_t>(crc ^ tmp ^ kTable[data[i] & 0x0F]);
        tmp = kTable[crc & 0x0F];
        crc = static_cast<uint16_t>((crc >> 4) & 0x0FFF);
        crc = static_cast<uint16_t>(crc ^ tmp ^ kTable[(data[i] >> 4) & 0x0F]);
    }
    return crc;
}

uint32_t calc_crc32(const uint8_t* data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint32_t>(data[i]);
        for (int b = 0; b < 8; ++b) {
            const uint32_t mask = static_cast<uint32_t>(-(static_cast<int32_t>(crc & 1u)));
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

void push_u16_le(std::vector<uint8_t>& v, uint16_t x) {
    v.push_back(static_cast<uint8_t>(x & 0xFFu));
    v.push_back(static_cast<uint8_t>((x >> 8) & 0xFFu));
}

void push_u32_le(std::vector<uint8_t>& v, uint32_t x) {
    v.push_back(static_cast<uint8_t>(x & 0xFFu));
    v.push_back(static_cast<uint8_t>((x >> 8) & 0xFFu));
    v.push_back(static_cast<uint8_t>((x >> 16) & 0xFFu));
    v.push_back(static_cast<uint8_t>((x >> 24) & 0xFFu));
}

void push_s32_le(std::vector<uint8_t>& v, int32_t x) {
    uint32_t u = 0;
    std::memcpy(&u, &x, sizeof(u));
    push_u32_le(v, u);
}

int32_t deg_to_semicircles(double deg) {
    return static_cast<int32_t>(std::llround(deg * (2147483648.0 / 180.0)));
}

std::vector<uint8_t> build_synthetic_fit(bool include_dev_data, bool use_compressed_ts) {
    std::vector<uint8_t> body;

    // 1. Definition local 0 -> global 0 (file_id): manufacturer(1,2B), product(2,2B), product_name(8,8B)
    body.push_back(0x40u); // def local 0
    body.push_back(0x00u); // reserved
    body.push_back(0x00u); // little-endian
    push_u16_le(body, 0u); // file_id
    body.push_back(3u);    // 3 fields
    body.insert(body.end(), {1u, 2u, 0x84u});
    body.insert(body.end(), {2u, 2u, 0x84u});
    body.insert(body.end(), {8u, 8u, 0x07u});

    // Data local 0 (file_id)
    body.push_back(0x00u);
    push_u16_le(body, 32u);   // synthetic manufacturer id
    push_u16_le(body, 4040u); // synthetic product id
    const char pname[8] = {'S', 'y', 'n', 't', 'h', 'G', 'P', 'S'};
    body.insert(body.end(), pname, pname + 8);

    // 2. Definition local 1 -> global 18 (session): sport(5, 1B)
    body.push_back(0x41u);
    body.push_back(0x00u);
    body.push_back(0x00u);
    push_u16_le(body, 18u);
    body.push_back(1u);
    body.insert(body.end(), {5u, 1u, 0x00u});

    // Data local 1 (session: sport=2 cycling)
    body.push_back(0x01u);
    body.push_back(2u);

    // 3. Definition local 2 -> global 20 (record): timestamp(253,4B), lat(0,4B), lon(1,4B), alt(2,2B)
    //    Optionally with developer data flag (0x20) + 1 dev field of 3 bytes to test skipping!
    body.push_back(static_cast<uint8_t>(0x42u | (include_dev_data ? 0x20u : 0x00u)));
    body.push_back(0x00u);
    body.push_back(0x00u);
    push_u16_le(body, 20u);
    body.push_back(4u);
    body.insert(body.end(), {253u, 4u, 0x86u});
    body.insert(body.end(), {0u, 4u, 0x85u});
    body.insert(body.end(), {1u, 4u, 0x85u});
    body.insert(body.end(), {2u, 2u, 0x84u});
    if (include_dev_data) {
        body.push_back(1u); // 1 dev field
        body.insert(body.end(), {0u, 3u, 0u}); // 3 bytes opaque dev payload
    }

    // Record 1 (Berlin Tiergarten synthetic)
    const uint32_t ts0 = 1136188800u; // 2026-01-01T08:00:00Z in FIT epoch
    body.push_back(0x02u);
    push_u32_le(body, ts0);
    push_s32_le(body, deg_to_semicircles(52.51450));
    push_s32_le(body, deg_to_semicircles(13.35010));
    push_u16_le(body, static_cast<uint16_t>((35.0 + 500.0) * 5.0));
    if (include_dev_data) {
        body.insert(body.end(), {0xAAu, 0xBBu, 0xCCu});
    }

    if (use_compressed_ts) {
        // Codex P1 regression: reuse the EXACT same local Definition 2 (which declares field 253
        // timestamp + lat + lon + alt + dev data); field 253 is omitted in the compressed payload!
        // Compressed timestamp header: bit7=1, local_type=2 (bits 6..5 = 0b10), offset5 = (ts0 + 5) & 0x1F
        const uint8_t off5 = static_cast<uint8_t>((ts0 + 5u) & 0x1Fu);
        body.push_back(static_cast<uint8_t>(0x80u | (2u << 5) | off5));
        push_s32_le(body, deg_to_semicircles(52.51500));
        push_s32_le(body, deg_to_semicircles(13.35100));
        push_u16_le(body, static_cast<uint16_t>((36.0 + 500.0) * 5.0));
        if (include_dev_data) {
            body.insert(body.end(), {0x11u, 0x22u, 0x33u});
        }
    }

    // Build 14-byte FIT header + body + 2-byte file CRC
    std::vector<uint8_t> fit;
    fit.push_back(14u);   // header size
    fit.push_back(0x20u); // protocol version 2.0
    push_u16_le(fit, 2100u);
    push_u32_le(fit, static_cast<uint32_t>(body.size()));
    fit.insert(fit.end(), {'.', 'F', 'I', 'T'});
    const uint16_t hdr_crc = calc_fit_crc16(fit.data(), 12u);
    push_u16_le(fit, hdr_crc);
    fit.insert(fit.end(), body.begin(), body.end());
    const uint16_t file_crc = calc_fit_crc16(fit.data(), fit.size());
    push_u16_le(fit, file_crc);
    return fit;
}

struct ZipBuildEntry {
    std::string name;
    std::vector<uint8_t> payload;
    uint16_t method = 0u; // 0=STORED, 8=DEFLATE
    uint32_t override_uncomp_size = 0u;
    uint32_t override_crc = 0u;
    bool use_overrides = false;
    uint32_t ext_attr = 0u;
};

std::vector<uint8_t> build_zip(const std::vector<ZipBuildEntry>& entries) {
    std::vector<uint8_t> out;
    std::vector<uint8_t> cd;

    for (const auto& e : entries) {
        const uint32_t lfh_offset = static_cast<uint32_t>(out.size());
        const uint32_t comp_size = static_cast<uint32_t>(e.payload.size());
        const uint32_t uncomp_size = e.use_overrides ? e.override_uncomp_size : comp_size;
        const uint32_t crc = e.use_overrides ? e.override_crc
                                             : calc_crc32(e.payload.data(), e.payload.size());

        // Local File Header
        push_u32_le(out, 0x04034B50u);
        push_u16_le(out, 20u);
        push_u16_le(out, 0u);
        push_u16_le(out, e.method);
        push_u16_le(out, 0u);
        push_u16_le(out, 0u);
        push_u32_le(out, crc);
        push_u32_le(out, comp_size);
        push_u32_le(out, uncomp_size);
        push_u16_le(out, static_cast<uint16_t>(e.name.size()));
        push_u16_le(out, 0u);
        out.insert(out.end(), e.name.begin(), e.name.end());
        out.insert(out.end(), e.payload.begin(), e.payload.end());

        // Central Directory Header
        push_u32_le(cd, 0x02014B50u);
        push_u16_le(cd, static_cast<uint16_t>((3u << 8) | 20u)); // Unix
        push_u16_le(cd, 20u);
        push_u16_le(cd, 0u);
        push_u16_le(cd, e.method);
        push_u16_le(cd, 0u);
        push_u16_le(cd, 0u);
        push_u32_le(cd, crc);
        push_u32_le(cd, comp_size);
        push_u32_le(cd, uncomp_size);
        push_u16_le(cd, static_cast<uint16_t>(e.name.size()));
        push_u16_le(cd, 0u);
        push_u16_le(cd, 0u);
        push_u16_le(cd, 0u);
        push_u16_le(cd, 0u);
        push_u32_le(cd, e.ext_attr);
        push_u32_le(cd, lfh_offset);
        cd.insert(cd.end(), e.name.begin(), e.name.end());
    }

    const uint32_t cd_offset = static_cast<uint32_t>(out.size());
    const uint32_t cd_size = static_cast<uint32_t>(cd.size());
    out.insert(out.end(), cd.begin(), cd.end());

    // EOCD
    push_u32_le(out, 0x06054B50u);
    push_u16_le(out, 0u);
    push_u16_le(out, 0u);
    push_u16_le(out, static_cast<uint16_t>(entries.size()));
    push_u16_le(out, static_cast<uint16_t>(entries.size()));
    push_u32_le(out, cd_size);
    push_u32_le(out, cd_offset);
    push_u16_le(out, 0u);
    return out;
}

void test_fit_parser_clean_room() {
    auto fit = build_synthetic_fit(/*include_dev_data=*/true, /*use_compressed_ts=*/true);
    int fd = write_temp_fd(fit.data(), fit.size());
    EXPECT_TRUE(fd >= 0);

    tv_rec_parsed_track_t track{};
    EXPECT_EQ(tv_rec_parse_fit_fd(fd, &track), TV_REC_OK);
    ::close(fd);

    EXPECT_EQ(track.format, TV_REC_FMT_FIT);
    EXPECT_EQ(track.sport_type, 2u);
    EXPECT_EQ(track.manufacturer_id, 32u);
    EXPECT_EQ(track.product_id, 4040u);
    EXPECT_TRUE(std::strcmp(track.product_name, "SynthGPS") == 0);
    EXPECT_EQ(track.point_count, 2u);
    if (track.point_count == 2u) {
        EXPECT_NEAR(track.points[0].lat_deg, 52.51450, 1e-5);
        EXPECT_NEAR(track.points[0].lon_deg, 13.35010, 1e-5);
        EXPECT_NEAR(track.points[0].altitude_m, 35.0f, 0.5f);
        EXPECT_NEAR(track.points[1].lat_deg, 52.51500, 1e-5);
        EXPECT_NEAR(track.points[1].lon_deg, 13.35100, 1e-5);
        EXPECT_EQ(track.points[1].timestamp_ms - track.points[0].timestamp_ms, 5000LL);
    }
    tv_rec_parsed_track_free(&track);

    // Hypothesis 2: truncated FIT must return TV_REC_ERR_CORRUPT_DATA cleanly
    tv_rec_parsed_track_t bad{};
    EXPECT_EQ(tv_rec_parse_fit_bytes(fit.data(), fit.size() - 5u, &bad), TV_REC_ERR_CORRUPT_DATA);
    tv_rec_parsed_track_free(&bad);
}

void test_gpx_and_tcx_parsers(const char* gpx_fixture_path) {
    // Parse existing Berlin synthetic GPX fixture via POSIX fd
    int fd = ::open(gpx_fixture_path, O_RDONLY);
    EXPECT_TRUE(fd >= 0);
    tv_rec_parsed_track_t gpx{};
    EXPECT_EQ(tv_rec_parse_gpx_fd(fd, &gpx), TV_REC_OK);
    ::close(fd);

    EXPECT_EQ(gpx.format, TV_REC_FMT_GPX);
    EXPECT_EQ(gpx.point_count, 4u);
    EXPECT_TRUE(std::strcmp(gpx.manufacturer_name, "traverse-synthetic-generator") == 0);
    if (gpx.point_count == 4u) {
        EXPECT_NEAR(gpx.points[0].lat_deg, 52.51450, 1e-6);
        EXPECT_NEAR(gpx.points[0].lon_deg, 13.35010, 1e-6);
        EXPECT_NEAR(gpx.points[0].altitude_m, 34.0f, 0.1f);
        EXPECT_EQ(gpx.points[1].timestamp_ms - gpx.points[0].timestamp_ms, 60000LL);
    }
    tv_rec_parsed_track_free(&gpx);

    // Multi-Track TCX test via fd
    const std::string tcx_xml =
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
        "<TrainingCenterDatabase xmlns=\"http://www.garmin.com/xmlschemas/TrainingCenterDatabase/v2\">\n"
        "  <Activities><Activity Sport=\"Biking\">\n"
        "    <Creator><Name>SyntheticUnit</Name></Creator>\n"
        "    <Lap><Track>\n"
        "      <Trackpoint><Time>2026-01-01T08:00:00Z</Time>"
        "        <Position><LatitudeDegrees>52.5145</LatitudeDegrees><LongitudeDegrees>13.3501</LongitudeDegrees></Position>"
        "        <AltitudeMeters>34.0</AltitudeMeters></Trackpoint>\n"
        "    </Track><Track>\n"
        "      <Trackpoint><Time>2026-01-01T08:05:00Z</Time>"
        "        <Position><LatitudeDegrees>52.5160</LatitudeDegrees><LongitudeDegrees>13.3600</LongitudeDegrees></Position>"
        "        <AltitudeMeters>36.5</AltitudeMeters></Trackpoint>\n"
        "    </Track></Lap>\n"
        "  </Activity></Activities>\n"
        "</TrainingCenterDatabase>\n";
    int tfd = write_temp_fd(reinterpret_cast<const uint8_t*>(tcx_xml.data()), tcx_xml.size());
    EXPECT_TRUE(tfd >= 0);
    tv_rec_parsed_track_t tcx{};
    EXPECT_EQ(tv_rec_parse_tcx_fd(tfd, &tcx), TV_REC_OK);
    ::close(tfd);

    EXPECT_EQ(tcx.format, TV_REC_FMT_TCX);
    EXPECT_EQ(tcx.sport_type, 2u);
    EXPECT_TRUE(std::strcmp(tcx.product_name, "SyntheticUnit") == 0);
    EXPECT_EQ(tcx.point_count, 2u);
    if (tcx.point_count == 2u) {
        EXPECT_EQ(tcx.points[0].segment_index, 0u);
        EXPECT_EQ(tcx.points[1].segment_index, 1u);
        EXPECT_NEAR(tcx.points[1].lat_deg, 52.5160, 1e-6);
    }
    tv_rec_parsed_track_free(&tcx);

    // Codex P1 regression: GPX memory amplification bomb (<trkpt lat='0' lon='0'/> x 450,000)
    // Raw input is ~10.8 MB (< 32 MiB), but 450,000 * 48 B * 2 > 43 MiB (> 32 MiB cap).
    // Parser MUST abort cleanly with TV_REC_ERR_CORRUPT_DATA before exceeding 32 MiB budget.
    {
        const std::string elem = "<trkpt lat='0' lon='0'/>";
        std::string gpx_bomb;
        gpx_bomb.reserve(elem.size() * 450000u + 64u);
        gpx_bomb.append("<gpx><trk><trkseg>");
        for (size_t i = 0; i < 450000u; ++i) {
            gpx_bomb.append(elem);
        }
        gpx_bomb.append("</trkseg></trk></gpx>");

        tv_rec_parsed_track_t bomb_track{};
        EXPECT_EQ(tv_rec_parse_gpx_bytes(reinterpret_cast<const uint8_t*>(gpx_bomb.data()),
                                         gpx_bomb.size(), &bomb_track),
                  TV_REC_ERR_CORRUPT_DATA);
        EXPECT_EQ(bomb_track.point_count, 0u);
        EXPECT_TRUE(bomb_track.points == nullptr);
        tv_rec_parsed_track_free(&bomb_track);
    }

    // Codex P1 regression: truncated/unclosed GPX and TCX must fail with TV_REC_ERR_CORRUPT_DATA
    {
        const std::string trunc_gpx =
            "<gpx><trk><trkseg><trkpt lat='0' lon='0'/><trkpt lat='0' lon='0.001'>"
            "<time>2026-01-01T00:00:00Z";
        tv_rec_parsed_track_t bad_gpx{};
        EXPECT_EQ(tv_rec_parse_gpx_bytes(reinterpret_cast<const uint8_t*>(trunc_gpx.data()),
                                         trunc_gpx.size(), &bad_gpx),
                  TV_REC_ERR_CORRUPT_DATA);
        EXPECT_EQ(bad_gpx.point_count, 0u);
        tv_rec_parsed_track_free(&bad_gpx);

        const std::string trunc_tcx =
            "<TrainingCenterDatabase><Activities><Activity Sport='Biking'><Lap><Track>"
            "<Trackpoint><Position><LatitudeDegrees>0</LatitudeDegrees>"
            "<LongitudeDegrees>0</LongitudeDegrees></Position></Trackpoint>";
        tv_rec_parsed_track_t bad_tcx{};
        EXPECT_EQ(tv_rec_parse_tcx_bytes(reinterpret_cast<const uint8_t*>(trunc_tcx.data()),
                                         trunc_tcx.size(), &bad_tcx),
                  TV_REC_ERR_CORRUPT_DATA);
        EXPECT_EQ(bad_tcx.point_count, 0u);
        tv_rec_parsed_track_free(&bad_tcx);
    }
}

std::vector<uint8_t> gzip_stored_member(const std::vector<uint8_t>& bytes) {
    std::vector<uint8_t> member{0x1f, 0x8b, 8, 0x1e, 0, 0, 0, 0, 0, 255};
    member.insert(member.end(), {0, 0, 'f', 0, 'c', 0});
    push_u16_le(member, static_cast<uint16_t>(calc_crc32(member.data(), member.size())));
    member.push_back(1);
    const auto len = static_cast<uint16_t>(bytes.size());
    push_u16_le(member, len);
    push_u16_le(member, static_cast<uint16_t>(~len));
    member.insert(member.end(), bytes.begin(), bytes.end());
    push_u32_le(member, calc_crc32(bytes.data(), bytes.size()));
    push_u32_le(member, len);
    return member;
}

void test_gzip_activities_in_zip() {
    const std::string gpx = "<gpx><trk><trkseg><trkpt lat='52.51' lon='13.35'/></trkseg></trk></gpx>";
    const std::string tcx = "<TrainingCenterDatabase><Activities><Activity Sport='Biking'><Lap><Track>"
        "<Trackpoint><Position><LatitudeDegrees>52.51</LatitudeDegrees><LongitudeDegrees>13.35</LongitudeDegrees>"
        "</Position></Trackpoint></Track></Lap></Activity></Activities></TrainingCenterDatabase>";
    const auto mid = gpx.begin() + static_cast<std::ptrdiff_t>(gpx.size() / 2u);
    auto multi = gzip_stored_member({gpx.begin(), mid});
    const auto tail = gzip_stored_member({mid, gpx.end()});
    multi.insert(multi.end(), tail.begin(), tail.end());

    using Tracks = std::vector<std::pair<int, size_t>>;
    Tracks tracks;
    auto import = [&](const std::vector<ZipBuildEntry>& entries) {
        tracks.clear();
        const auto zip = build_zip(entries);
        const int fd = write_temp_fd(zip.data(), zip.size());
        const auto st = tv_rec_import_track_words_fd(fd, TV_REC_FMT_UNKNOWN,
            [](int format, const int64_t*, size_t n, void* ctx) {
                static_cast<Tracks*>(ctx)->emplace_back(format, n / TV_REC_FIX_WORDS);
                return TV_REC_OK;
            }, &tracks);
        EXPECT_TRUE(::fcntl(fd, F_GETFD) != -1);
        ::close(fd);
        return st;
    };
    EXPECT_EQ(import({{"activities/a.fit.gz", gzip_stored_member(build_synthetic_fit(true, true))},
                      {"activities/b.GPX.GZ", multi},
                      {"activities/c.tcx.gz", gzip_stored_member({tcx.begin(), tcx.end()})}}), TV_REC_OK);
    EXPECT_TRUE((tracks == Tracks{{TV_REC_FMT_FIT, 2}, {TV_REC_FMT_GPX, 1}, {TV_REC_FMT_TCX, 1}}));

    for (size_t offset : {multi.size() - 8, multi.size() - 4, size_t{16}}) {
        auto corrupt = multi;
        corrupt[offset] ^= 1;
        EXPECT_EQ(import({{"activities/b.gpx.gz", corrupt}}), TV_REC_ERR_CORRUPT_DATA);
        EXPECT_TRUE(tracks.empty());
    }
    const std::vector<uint8_t> over_ratio{
        0x1f, 0x8b, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0xff, 0xed, 0xdc, 0xb1, 0x0d, 0x83,
        0x30, 0x14, 0x04, 0xd0, 0x55, 0xdc, 0xb9, 0xc3, 0x02, 0xe4, 0xce, 0x78, 0x17, 0x0a, 0x44,
        0x01, 0x4a, 0x50, 0xe2, 0x22, 0xe3, 0x47, 0x20, 0x31, 0x03, 0xcd, 0x7b, 0xc5, 0xfd, 0x2b,
        0x6e, 0x86, 0x5f, 0xd6, 0xe3, 0x57, 0x4b, 0xfb, 0x6c, 0x57, 0x7c, 0x97, 0xf5, 0xba, 0x47,
        0x0b, 0xfb, 0xdc, 0xa6, 0x98, 0x87, 0x2e, 0xf7, 0x31, 0xec, 0xef, 0xd7, 0x14, 0xfb, 0xb1,
        0x1b, 0x73, 0x4c, 0xb5, 0xa4, 0x7b, 0x78, 0x96, 0x1a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0xc7, 0x95, 0x74, 0x7e, 0x10,
        0xf8, 0x03, 0xd1, 0xb5, 0xc5, 0x53, 0x47, 0x40, 0x00, 0x00
    };
    EXPECT_EQ(import({{"activities/b.gpx.gz", over_ratio}}), TV_REC_ERR_CORRUPT_DATA);
    EXPECT_TRUE(tracks.empty());
}

void test_zip_streaming_and_hypothesis2_security() {
    // 1. Valid ZIP with STORED entry + valid RFC 1951 DEFLATE entry (fixed Huffman)
    const std::string gpx_text =
        "<gpx version=\"1.1\"><trk><trkseg>"
        "<trkpt lat=\"52.5145\" lon=\"13.3501\"><time>2026-01-01T08:00:00Z</time></trkpt>"
        "</trkseg></trk></gpx>";

    // Raw RFC 1951 deflate stream (fixed Huffman) of "HELLO_TRAVERSE_ZIP_DEFLATE_OK"
    // Generated with raw deflate (wbits=-15): verified below by CRC32 + exact string check
    const std::string deflated_expected = "HELLO_TRAVERSE_ZIP_DEFLATE_OK";
    // Build a valid stored-block RFC 1951 stream (BTYPE=00, BFINAL=1) + fixed Huffman literal test
    std::vector<uint8_t> raw_deflate_stored;
    raw_deflate_stored.push_back(0x01u); // BFINAL=1, BTYPE=00
    const uint16_t dlen = static_cast<uint16_t>(deflated_expected.size());
    push_u16_le(raw_deflate_stored, dlen);
    push_u16_le(raw_deflate_stored, static_cast<uint16_t>(dlen ^ 0xFFFFu));
    raw_deflate_stored.insert(raw_deflate_stored.end(), deflated_expected.begin(),
                              deflated_expected.end());

    // Also include a genuine compressed RFC 1951 fixed-Huffman stream of "AAAAAAAAAA" (10 'A's):
    // Literal 'A' (65 -> 8-bit fixed code 0x71 reversed -> bits) + length 9 dist 1 + EOB.
    // Specifically zlib.compress(b"AAAAAAAAAA")[2:-4] = {0x73, 0x74, 0x84, 0x01, 0x00}
    const std::string rep_expected(10u, 'A');
    const std::vector<uint8_t> raw_deflate_lz77 = {0x73u, 0x74u, 0x84u, 0x01u, 0x00u};

    ZipBuildEntry e1;
    e1.name = "activities/loop.gpx";
    e1.payload.assign(gpx_text.begin(), gpx_text.end());
    e1.method = 0u;

    ZipBuildEntry e2;
    e2.name = "activities/note_stored_deflate.txt";
    e2.payload = raw_deflate_stored;
    e2.method = 8u;
    e2.use_overrides = true;
    e2.override_uncomp_size = static_cast<uint32_t>(deflated_expected.size());
    e2.override_crc = calc_crc32(reinterpret_cast<const uint8_t*>(deflated_expected.data()),
                                 deflated_expected.size());

    ZipBuildEntry e3;
    e3.name = "activities/lz77_deflate.txt";
    e3.payload = raw_deflate_lz77;
    e3.method = 8u;
    e3.use_overrides = true;
    e3.override_uncomp_size = static_cast<uint32_t>(rep_expected.size());
    e3.override_crc = calc_crc32(reinterpret_cast<const uint8_t*>(rep_expected.data()),
                                 rep_expected.size());

    // Genuine RFC 1951 dynamic Huffman (BTYPE=2) compressed 4-point Berlin synthetic GPX
    const std::vector<uint8_t> raw_deflate_dynamic_gpx = {
        0x8du, 0xd1u, 0xc1u, 0x0au, 0xc3u, 0x20u, 0x0cu, 0x00u, 0xd0u, 0x5fu, 0x29u, 0xdeu,
        0xa7u, 0x49u, 0x34u, 0xb2u, 0x0du, 0xebu, 0x57u, 0xecu, 0xb4u, 0xdbu, 0x0eu, 0x52u,
        0xcau, 0xdcu, 0x56u, 0x5au, 0x19u, 0xfbu, 0xfcu, 0x59u, 0x61u, 0xc3u, 0xb2u, 0x51u,
        0x0au, 0x21u, 0x11u, 0xa2u, 0x8fu, 0x60u, 0x5cu, 0x37u, 0xbcu, 0x9au, 0x67u, 0x18u,
        0xa7u, 0xfeu, 0x71u, 0x6fu, 0x05u, 0x4au, 0x14u, 0xdeu, 0xa5u, 0xf1u, 0x5au, 0xd2u,
        0x14u, 0xbau, 0x52u, 0x87u, 0xd4u, 0xc4u, 0x4bu, 0x6au, 0x05u, 0x93u, 0x64u, 0x34u,
        0x0cu, 0xa2u, 0x89u, 0xe5u, 0xb2u, 0x96u, 0x9au, 0x01u, 0x21u, 0xbfu, 0x08u, 0x31u,
        0x78u, 0x6du, 0x24u, 0x38u, 0x35u, 0x9fu, 0x5cu, 0xeau, 0x6fu, 0xc1u, 0x13u, 0x90u,
        0xddu, 0x01u, 0xe6u, 0x38u, 0xc1u, 0xfeu, 0x08u, 0x90u, 0xe3u, 0xecu, 0x54u, 0x69u,
        0xe5u, 0x32u, 0xabu, 0xbfu, 0x38u, 0xd3u, 0x02u, 0x67u, 0xa8u, 0x70u, 0x5eu, 0xc1u,
        0x71u, 0x0bu, 0x6eu, 0xb1u, 0xc6u, 0x2du, 0xd2u, 0x17u, 0xe7u, 0xd5u, 0xc9u, 0x69u,
        0x0bu, 0x6eu, 0x0eu, 0x0bu, 0x9cu, 0x4du, 0x35u, 0x39u, 0xadu, 0xe0u, 0xfau, 0x1fu,
        0xaeu, 0x3eu, 0x9fu, 0xafu, 0xcau, 0x2au, 0x54u, 0xdeu, 0x91u, 0x7fu, 0x03u,
    };
    ZipBuildEntry e4;
    e4.name = "activities/dynamic_deflate.gpx";
    e4.payload = raw_deflate_dynamic_gpx;
    e4.method = 8u;
    e4.use_overrides = true;
    e4.override_uncomp_size = 425u;
    e4.override_crc = 0x539C5015u;

    auto valid_zip = build_zip({e1, e2, e3, e4});
    int zfd = write_temp_fd(valid_zip.data(), valid_zip.size());
    EXPECT_TRUE(zfd >= 0);

    struct ZipCapture {
        int count = 0;
        size_t gpx_pts = 0;
        size_t dyn_gpx_pts = 0;
        std::string note;
        std::string rep;
    } cap{};

    auto cb = [](const tv_rec_zip_entry_info_t* info, const uint8_t* data, size_t len,
                 void* ctx) -> tv_rec_status_t {
        auto* c = static_cast<ZipCapture*>(ctx);
        ++c->count;
        if (std::strcmp(info->path, "activities/loop.gpx") == 0) {
            tv_rec_parsed_track_t t{};
            tv_rec_status_t st = tv_rec_parse_gpx_bytes(data, len, &t);
            if (st == TV_REC_OK) {
                c->gpx_pts = t.point_count;
            }
            tv_rec_parsed_track_free(&t);
            return st;
        }
        if (std::strcmp(info->path, "activities/dynamic_deflate.gpx") == 0) {
            tv_rec_parsed_track_t t{};
            tv_rec_status_t st = tv_rec_parse_gpx_bytes(data, len, &t);
            if (st == TV_REC_OK) {
                c->dyn_gpx_pts = t.point_count;
            }
            tv_rec_parsed_track_free(&t);
            return st;
        }
        if (std::strcmp(info->path, "activities/note_stored_deflate.txt") == 0) {
            c->note.assign(reinterpret_cast<const char*>(data), len);
        }
        if (std::strcmp(info->path, "activities/lz77_deflate.txt") == 0) {
            c->rep.assign(reinterpret_cast<const char*>(data), len);
        }
        return TV_REC_OK;
    };

    EXPECT_EQ(tv_rec_stream_zip_fd(zfd, cb, &cap), TV_REC_OK);
    std::vector<size_t> point_counts;
    const auto on_track = [](int format, const int64_t* words, size_t count, void* context) {
        if (format != TV_REC_FMT_GPX || !words) return TV_REC_ERR_CORRUPT_DATA;
        static_cast<std::vector<size_t>*>(context)->push_back(count / TV_REC_FIX_WORDS);
        return TV_REC_OK;
    };
    EXPECT_EQ(tv_rec_import_track_words_fd(zfd, 0, on_track, &point_counts), TV_REC_OK);
    EXPECT_TRUE((point_counts == std::vector<size_t>{1, 4}));
    ::close(zfd);
    EXPECT_EQ(cap.count, 4);
    EXPECT_EQ(cap.gpx_pts, 1u);
    EXPECT_EQ(cap.dyn_gpx_pts, 4u);
    EXPECT_TRUE(cap.note == deflated_expected);
    EXPECT_TRUE(cap.rep == rep_expected);

    auto noop_cb = [](const tv_rec_zip_entry_info_t*, const uint8_t*, size_t,
                      void*) -> tv_rec_status_t { return TV_REC_OK; };

    // Hypothesis 2A: Zip-slip "../evil.gpx"
    {
        ZipBuildEntry bad;
        bad.name = std::string("..") + "/evil.gpx";
        bad.payload = {'x'};
        auto z = build_zip({bad});
        EXPECT_EQ(tv_rec_stream_zip_bytes(z.data(), z.size(), noop_cb, nullptr),
                  TV_REC_ERR_CORRUPT_DATA);
    }

    // Hypothesis 2B: Absolute path "/etc/passwd"
    {
        ZipBuildEntry bad;
        bad.name = "/etc/passwd";
        bad.payload = {'x'};
        auto z = build_zip({bad});
        EXPECT_EQ(tv_rec_stream_zip_bytes(z.data(), z.size(), noop_cb, nullptr),
                  TV_REC_ERR_CORRUPT_DATA);
    }

    // Hypothesis 2C: Backslash traversal
    {
        ZipBuildEntry bad;
        bad.name = "activities\\evil.gpx";
        bad.payload = {'x'};
        auto z = build_zip({bad});
        EXPECT_EQ(tv_rec_stream_zip_bytes(z.data(), z.size(), noop_cb, nullptr),
                  TV_REC_ERR_CORRUPT_DATA);
    }

    // Hypothesis 2D: Symlink entry (Unix mode S_IFLNK = 0xA000)
    {
        ZipBuildEntry bad;
        bad.name = "activities/link.gpx";
        bad.payload = {'/', 'e', 't', 'c'};
        bad.ext_attr = 0xA1FF0000u;
        auto z = build_zip({bad});
        EXPECT_EQ(tv_rec_stream_zip_bytes(z.data(), z.size(), noop_cb, nullptr),
                  TV_REC_ERR_CORRUPT_DATA);
    }

    // Hypothesis 2E: Zip-bomb exceeding 100:1 compression ratio (declared)
    {
        ZipBuildEntry bomb;
        bomb.name = "activities/bomb.gpx";
        bomb.payload = raw_deflate_lz77; // 5 bytes
        bomb.method = 8u;
        bomb.use_overrides = true;
        bomb.override_uncomp_size = 50000u; // 10,000:1 > 100:1
        bomb.override_crc = 0u;
        auto z = build_zip({bomb});
        EXPECT_EQ(tv_rec_stream_zip_bytes(z.data(), z.size(), noop_cb, nullptr),
                  TV_REC_ERR_CORRUPT_DATA);
    }

    // Hypothesis 2F: Oversized entry (> 64 MiB declared)
    {
        ZipBuildEntry huge;
        huge.name = "activities/huge.gpx";
        huge.payload = raw_deflate_lz77;
        huge.method = 8u;
        huge.use_overrides = true;
        huge.override_uncomp_size = TV_REC_ZIP_MAX_ENTRY_BYTES + 1u;
        huge.override_crc = 0u;
        auto z = build_zip({huge});
        EXPECT_EQ(tv_rec_stream_zip_bytes(z.data(), z.size(), noop_cb, nullptr),
                  TV_REC_ERR_CORRUPT_DATA);
    }

    // Hypothesis 2G: Spoofed header (claims 10 bytes) hiding a 5000-byte DEFLATE bomb (217:1 > 100:1)
    {
        const std::vector<uint8_t> spoofed_deflate_bomb = {
            0xedu, 0xc1u, 0x31u, 0x01u, 0x00u, 0x00u, 0x00u, 0xc2u,
            0xa0u, 0x6cu, 0xebu, 0x5fu, 0xcau, 0x14u, 0x7eu, 0x40u,
            0x01u, 0x00u, 0x00u, 0x00u, 0x00u, 0x6fu, 0x03u,
        };
        ZipBuildEntry bomb;
        bomb.name = "activities/spoofed_bomb.gpx";
        bomb.payload = spoofed_deflate_bomb;
        bomb.method = 8u;
        bomb.use_overrides = true;
        bomb.override_uncomp_size = 10u; // Lies about small size to bypass header check
        bomb.override_crc = 0u;
        auto z = build_zip({bomb});
        EXPECT_EQ(tv_rec_stream_zip_bytes(z.data(), z.size(), noop_cb, nullptr),
                  TV_REC_ERR_CORRUPT_DATA);
    }

    // Codex P0 regression: ZIP entry exceeding 32 MiB combined in-memory buffer budget (ADR-003 §2.4)
    {
        // Case A: 40 MiB declared STORED entry -> rejected before allocation
        ZipBuildEntry stored_40m;
        stored_40m.name = "activities/large_stored.gpx";
        stored_40m.payload = {'x'};
        stored_40m.method = 0u;
        stored_40m.use_overrides = true;
        stored_40m.override_uncomp_size = 40u * 1024u * 1024u;
        stored_40m.override_crc = 0u;
        auto z1 = build_zip({stored_40m});
        // Patch CD/LFH comp_size to 40 MiB as well to simulate a genuine 40 MiB STORED header
        // (build_zip puts comp_size = payload.size(); test combined DEFLATE budget directly too)
        EXPECT_EQ(tv_rec_stream_zip_bytes(z1.data(), z1.size(), noop_cb, nullptr),
                  TV_REC_ERR_CORRUPT_DATA);

        // Case B: DEFLATE entry whose declared comp_size + uncomp_size exceeds 32 MiB
        ZipBuildEntry deflate_over_32m;
        deflate_over_32m.name = "activities/large_deflate.gpx";
        deflate_over_32m.payload = raw_deflate_lz77;
        deflate_over_32m.method = 8u;
        deflate_over_32m.use_overrides = true;
        deflate_over_32m.override_uncomp_size = 33u * 1024u * 1024u;
        deflate_over_32m.override_crc = 0u;
        auto z2 = build_zip({deflate_over_32m});
        EXPECT_EQ(tv_rec_stream_zip_bytes(z2.data(), z2.size(), noop_cb, nullptr),
                  TV_REC_ERR_CORRUPT_DATA);

        // Case C: Empty fixed-Huffman DEFLATE block DoS (20,000 empty blocks -> 0 output bytes)
        std::vector<uint8_t> empty_blocks_deflate;
        uint64_t bitbuf = 0ull;
        int bitcnt = 0;
        auto push_bits = [&](uint32_t v, int n) {
            bitbuf |= static_cast<uint64_t>(v) << bitcnt;
            bitcnt += n;
            while (bitcnt >= 8) {
                empty_blocks_deflate.push_back(static_cast<uint8_t>(bitbuf & 0xFFu));
                bitbuf >>= 8;
                bitcnt -= 8;
            }
        };
        for (int i = 0; i < 20000; ++i) {
            push_bits(0u, 1); // BFINAL=0
            push_bits(1u, 2); // BTYPE=01 (fixed Huffman)
            push_bits(0u, 7); // symbol 256 (EOB) = 7 zero bits
        }
        push_bits(1u, 1); // BFINAL=1
        push_bits(1u, 2); // BTYPE=01
        push_bits(0u, 7); // EOB
        if (bitcnt > 0) {
            empty_blocks_deflate.push_back(static_cast<uint8_t>(bitbuf & 0xFFu));
        }
        ZipBuildEntry empty_dos;
        empty_dos.name = "activities/empty_blocks.gpx";
        empty_dos.payload = empty_blocks_deflate;
        empty_dos.method = 8u;
        empty_dos.use_overrides = true;
        empty_dos.override_uncomp_size = 0u;
        empty_dos.override_crc = 0u;
        auto z3 = build_zip({empty_dos});
        EXPECT_EQ(tv_rec_stream_zip_bytes(z3.data(), z3.size(), noop_cb, nullptr),
                  TV_REC_ERR_CORRUPT_DATA);
    }
}

} // namespace

int main(int argc, char** argv) {
    try {
        test_fit_parser_clean_room();
        if (argc > 1) {
            test_gpx_and_tcx_parsers(argv[1]);
        } else {
            std::fprintf(stderr, "FAIL: missing synthetic_berlin_loop.gpx argument\n");
            ++g_failures;
        }
        test_gzip_activities_in_zip();
        test_zip_streaming_and_hypothesis2_security();

        if (g_failures != 0) {
            std::fprintf(stderr, "test_parsers: %d failure(s)\n", g_failures);
            return EXIT_FAILURE;
        }
        std::printf("test_parsers: PASS\n");
        return EXIT_SUCCESS;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "FAIL: uncaught exception: %s\n", e.what());
        return EXIT_FAILURE;
    }
}
