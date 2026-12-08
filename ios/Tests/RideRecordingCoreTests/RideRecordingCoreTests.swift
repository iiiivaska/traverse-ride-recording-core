import CRideRecordingCore
import Foundation
import XCTest
@testable import RideRecordingCore

final class RideRecordingCoreTests: XCTestCase {
    func testABIVersionAndH3Pin() {
        XCTAssertEqual(RideRecordingABI.version, 1)
        XCTAssertEqual(RideRecordingABI.h3MajorPin, 4)
    }

    func testBufferRoundTrip() {
        XCTAssertEqual(RideRecordingABI.allocateZeroedByteCount(64), 64)
        XCTAssertNil(RideRecordingABI.allocateZeroedByteCount(0))
    }

    func testWALCrashTailAndGapRecovery() throws {
        let tmpPath = NSTemporaryDirectory() + "tv_rec_swift_\(UUID().uuidString).wal"
        defer { try? FileManager.default.removeItem(atPath: tmpPath) }

        let wal = try DurableWAL(path: tmpPath)
        try wal.append(GPSFix(timestampMs: 1_767_254_400_000, latitude: 52.5145, longitude: 13.3501))
        try wal.append(GPSFix(timestampMs: 1_767_254_401_000, latitude: 52.5146, longitude: 13.3502))
        // 120s OEM-kill gap
        try wal.append(GPSFix(timestampMs: 1_767_254_521_000, latitude: 52.5160, longitude: 13.3520))
        try wal.close()

        // Append 5 corrupt bytes simulating sudden power loss
        let handle = try FileHandle(forWritingTo: URL(fileURLWithPath: tmpPath))
        defer { try? handle.close() }
        try handle.seekToEnd()
        try handle.write(contentsOf: Data([0xDE, 0xAD, 0xBE, 0xEF, 0x01]))

        let recovered = try DurableWAL.recover(path: tmpPath, gapBreakMs: 30_000)
        XCTAssertEqual(recovered.formatVersion, 1)
        XCTAssertEqual(recovered.fixes.count, 3)
        XCTAssertTrue(recovered.droppedCorruptTail)
        XCTAssertEqual(recovered.truncatedTailBytes, 5)
        XCTAssertEqual(recovered.segmentCount, 2)
        XCTAssertEqual(recovered.gapBreakCount, 1)
        XCTAssertEqual(recovered.fixes[0].segmentIndex, 0)
        XCTAssertEqual(recovered.fixes[2].segmentIndex, 1)
    }

    func testAntiCheatDownhillVsMotorized() throws {
        let metersPerDegLat = 111_195.0
        let speedMps = 58.0 / 3.6
        let dLat = speedMps / metersPerDegLat
        let originLat = 52.5020

        let fixes = (0...35).map { sec in
            GPSFix(
                timestampMs: 1_767_254_400_000 + Int64(sec) * 1000,
                latitude: originLat + Double(sec) * dLat,
                longitude: 13.3500,
                altitudeMeters: 100,
                horizontalAccuracyMeters: 4,
                speedMetersPerSecond: Float(speedMps)
            )
        }

        // -6% descent -> CLEAN
        let downhill = try RideRecordingABI.classifySegments(fixes: fixes) { lat, _ in
            200.0 - (lat - originLat) * metersPerDegLat * 0.06
        }
        XCTAssertEqual(downhill.suspectedMotorizedCount, 0)
        XCTAssertEqual(downhill.segments.first?.classification, .clean)

        // +1% uphill > 25s -> SUSPECTED_MOTORIZED
        let uphill = try RideRecordingABI.classifySegments(fixes: fixes) { lat, _ in
            200.0 + (lat - originLat) * metersPerDegLat * 0.01
        }
        XCTAssertGreaterThanOrEqual(uphill.suspectedMotorizedCount, 1)
        XCTAssertTrue(uphill.segments.contains { $0.classification == .suspectedMotorized })
    }

    func testGPXAndTCXParseFromSwift() throws {
        let gpx = """
        <?xml version="1.0" encoding="UTF-8"?>
        <gpx version="1.1" creator="swift-synth">
          <trk><name>Berlin Loop</name><trkseg>
            <trkpt lat="52.5145" lon="13.3501"><ele>34.0</ele><time>2026-01-01T08:00:00Z</time></trkpt>
            <trkpt lat="52.5152" lon="13.3550"><ele>34.5</ele><time>2026-01-01T08:01:00Z</time></trkpt>
          </trkseg></trk>
        </gpx>
        """
        let parsedGpx = try RideRecordingABI.parseGPX(Data(gpx.utf8))
        XCTAssertEqual(parsedGpx.format, .gpx)
        XCTAssertEqual(parsedGpx.points.count, 2)
        XCTAssertEqual(parsedGpx.manufacturerName, "swift-synth")
        XCTAssertEqual(parsedGpx.trackName, "Berlin Loop")

        let tcx = """
        <TrainingCenterDatabase>
          <Activities><Activity Sport="Biking"><Lap><Track>
            <Trackpoint><Time>2026-01-01T08:00:00Z</Time>
              <Position><LatitudeDegrees>52.5145</LatitudeDegrees><LongitudeDegrees>13.3501</LongitudeDegrees></Position>
            </Trackpoint>
          </Track></Lap></Activity></Activities>
        </TrainingCenterDatabase>
        """
        let parsedTcx = try RideRecordingABI.parseTCX(Data(tcx.utf8))
        XCTAssertEqual(parsedTcx.format, .tcx)
        XCTAssertEqual(parsedTcx.sportType, 2)
        XCTAssertEqual(parsedTcx.points.count, 1)

        // Corrupt FIT and corrupt ZIP both throw RideRecordingError.corruptData
        XCTAssertThrowsError(try RideRecordingABI.parseFIT(Data([0x0E, 0x20, 0x00]))) { err in
            XCTAssertEqual(err as? RideRecordingError, .corruptData)
        }
        XCTAssertThrowsError(try RideRecordingABI.streamZIP(Data([0x50, 0x4B, 0x03, 0x04])) { _, _ in }) { err in
            XCTAssertEqual(err as? RideRecordingError, .corruptData)
        }
    }

    func testCellsetAndCircleClipRoundTrip() throws {
        let cells: [UInt64] = [
            0x8a1f_1d48_8017_fff,
            0x8a1f_1d48_8007_fff,
            0x8a1f_1d48_800f_fff,
            0x8a1f_1d48_8007_fff,
        ]
        let encoded = try RideRecordingABI.encodeCellset(cells)
        XCTAssertEqual(encoded[0], 1)
        XCTAssertEqual(encoded[1], 4)

        let decoded = try RideRecordingABI.decodeCellset(encoded)
        XCTAssertEqual(decoded.h3Major, 4)
        XCTAssertEqual(decoded.cellIds, [
            0x8a1f_1d48_8007_fff,
            0x8a1f_1d48_800f_fff,
            0x8a1f_1d48_8017_fff,
        ])

        // Pass-through circle clip check
        let clat = 52.5150
        let clon = 13.3600
        let dlat = 600.0 / 111_195.0
        let pts = [
            GPSFix(timestampMs: 1_767_254_400_000, latitude: clat - dlat, longitude: clon),
            GPSFix(timestampMs: 1_767_254_520_000, latitude: clat + dlat, longitude: clon),
        ]
        let clipped = try RideRecordingABI.clipCircles(
            points: pts,
            circles: [ClipCircle(centerLatitude: clat, centerLongitude: clon, radiusMeters: 200.0)],
            seed: 42
        )
        XCTAssertEqual(clipped.segmentCount, 2)
        XCTAssertEqual(clipped.points.count, 4)
        XCTAssertGreaterThanOrEqual(clipped.appliedTrimMeters, 50.0)
        XCTAssertLessThanOrEqual(clipped.appliedTrimMeters, 150.0)
    }

    func testZstdDecompressGridDiskK1AndTrackCellsWithElevationLinkInSwiftPM() throws {
        // Real `zstd -1 --check` frame of 5000 copies of 'A' (exercises Huffman/FSE + XXH64)
        let rleZstd: [UInt8] = [
            0x28, 0xB5, 0x2F, 0xFD, 0x04, 0x48, 0x4D, 0x00, 0x00, 0x10, 0x41,
            0x41, 0x01, 0x00, 0x83, 0xD3, 0x03, 0x2C, 0xD0, 0xB3, 0x14, 0xAE
        ]
        var decoded = tv_rec_buffer_t()
        let zstStatus = rleZstd.withUnsafeBufferPointer { buf in
            tv_rec_zstd_decompress(buf.baseAddress, buf.count, 8192, &decoded)
        }
        defer { tv_rec_buffer_free(&decoded) }
        XCTAssertEqual(zstStatus, TV_REC_OK)
        XCTAssertEqual(decoded.len, 5000)
        XCTAssertEqual(decoded.data?[0], UInt8(ascii: "A"))
        XCTAssertEqual(decoded.data?[4999], UInt8(ascii: "A"))

        var origin: UInt64 = 0
        XCTAssertEqual(tv_rec_lat_lng_to_cell(55.7539, 37.6208, 10, &origin), TV_REC_OK)
        var disk = [UInt64](repeating: 0, count: 7)
        var diskCount: Int = 0
        let diskStatus = disk.withUnsafeMutableBufferPointer { buf in
            tv_rec_grid_disk_k1(origin, buf.baseAddress, 7, &diskCount)
        }
        XCTAssertEqual(diskStatus, TV_REC_OK)
        XCTAssertEqual(diskCount, 7)
        XCTAssertTrue(disk.prefix(diskCount).contains(origin))

        var outCells: UnsafeMutablePointer<UInt64>?
        var outCount: Int = 0
        XCTAssertEqual(
            tv_rec_track_to_cells_with_elevation(nil, 0, 10, 0, nil, nil, &outCells, &outCount),
            TV_REC_ERR_INVALID_ARG
        )
        XCTAssertNil(outCells)
        XCTAssertEqual(outCount, 0)
    }
}
