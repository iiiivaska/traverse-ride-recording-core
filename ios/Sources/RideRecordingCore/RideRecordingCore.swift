import CRideRecordingCore
import Foundation

public enum RideRecordingError: Error, Equatable, Sendable {
    case invalidArgument
    case outOfMemory
    case ioFailure
    case corruptData
    case unsupportedVersion
    case unknown(UInt32)

    init(status: tv_rec_status_t) {
        switch status {
        case TV_REC_ERR_INVALID_ARG:
            self = .invalidArgument
        case TV_REC_ERR_OUT_OF_MEMORY:
            self = .outOfMemory
        case TV_REC_ERR_IO:
            self = .ioFailure
        case TV_REC_ERR_CORRUPT_DATA:
            self = .corruptData
        case TV_REC_ERR_UNSUPPORTED_VERSION:
            self = .unsupportedVersion
        default:
            self = .unknown(status.rawValue)
        }
    }
}

public struct GPSFix: Equatable, Sendable {
    public var timestampMs: Int64
    public var latitude: Double
    public var longitude: Double
    public var altitudeMeters: Float
    public var horizontalAccuracyMeters: Float
    public var speedMetersPerSecond: Float
    public var segmentIndex: UInt32
    public var flags: UInt32

    public init(
        timestampMs: Int64,
        latitude: Double,
        longitude: Double,
        altitudeMeters: Float = .nan,
        horizontalAccuracyMeters: Float = 0,
        speedMetersPerSecond: Float = .nan,
        segmentIndex: UInt32 = 0,
        flags: UInt32 = 0
    ) {
        self.timestampMs = timestampMs
        self.latitude = latitude
        self.longitude = longitude
        self.altitudeMeters = altitudeMeters
        self.horizontalAccuracyMeters = horizontalAccuracyMeters
        self.speedMetersPerSecond = speedMetersPerSecond
        self.segmentIndex = segmentIndex
        self.flags = flags
    }

    init(cValue: tv_rec_gps_fix_t) {
        self.timestampMs = cValue.timestamp_ms
        self.latitude = cValue.lat_deg
        self.longitude = cValue.lon_deg
        self.altitudeMeters = cValue.altitude_m
        self.horizontalAccuracyMeters = cValue.horizontal_accuracy_m
        self.speedMetersPerSecond = cValue.speed_mps
        self.segmentIndex = cValue.segment_index
        self.flags = cValue.flags
    }

    var cValue: tv_rec_gps_fix_t {
        tv_rec_gps_fix_t(
            timestamp_ms: timestampMs,
            lat_deg: latitude,
            lon_deg: longitude,
            altitude_m: altitudeMeters,
            horizontal_accuracy_m: horizontalAccuracyMeters,
            speed_mps: speedMetersPerSecond,
            segment_index: segmentIndex,
            flags: flags
        )
    }
}

public struct WALRecoveryResult: Equatable, Sendable {
    public let fixes: [GPSFix]
    public let formatVersion: UInt8
    public let droppedCorruptTail: Bool
    public let segmentCount: UInt32
    public let gapBreakCount: UInt32
    public let truncatedTailBytes: Int
}

public enum SegmentClassification: UInt32, Equatable, Sendable {
    case clean = 0
    case suspectedMotorized = 1
    case interpolatedGap = 2
    case breakTeleport = 3
    case driftFiltered = 4
    case unverifiedNoTimestamp = 5
}

public struct ClassifiedSegment: Equatable, Sendable {
    public let startIndex: Int
    public let endIndex: Int
    public let outputSegmentId: UInt32
    public let classification: SegmentClassification
    public let maxSpeedKmh: Double
    public let averageGradePercent: Double
    public let distanceMeters: Double
    public let durationMs: Int64
    public let needsInterpolation: Bool
}

public struct AntiCheatResult: Equatable, Sendable {
    public let segments: [ClassifiedSegment]
    public let pointDiscarded: [Bool]
    public let suspectedMotorizedCount: UInt32
    public let teleportBreakCount: UInt32
    public let interpolationGapCount: UInt32
    public let driftFilteredCount: UInt32
}

public enum ImportFormat: UInt32, Equatable, Sendable {
    case unknown = 0
    case fit = 1
    case gpx = 2
    case tcx = 3
}

public struct ParsedTrack: Equatable, Sendable {
    public let points: [GPSFix]
    public let format: ImportFormat
    public let sportType: UInt16
    public let manufacturerId: UInt16
    public let productId: UInt16
    public let manufacturerName: String
    public let productName: String
    public let trackName: String
}

public struct ClipCircle: Equatable, Sendable {
    public let centerLatitude: Double
    public let centerLongitude: Double
    public let radiusMeters: Double

    public init(centerLatitude: Double, centerLongitude: Double, radiusMeters: Double) {
        self.centerLatitude = centerLatitude
        self.centerLongitude = centerLongitude
        self.radiusMeters = radiusMeters
    }
}

public struct ClippedTrack: Equatable, Sendable {
    public let points: [GPSFix]
    public let segmentCount: UInt32
    public let appliedTrimMeters: Double
}

public final class DurableWAL {
    private var handle: OpaquePointer?

    public init(path: String) throws {
        var rawHandle: OpaquePointer?
        let status = path.withCString { cPath in
            tv_rec_wal_open(cPath, &rawHandle)
        }
        guard status == TV_REC_OK, let opened = rawHandle else {
            throw RideRecordingError(status: status)
        }
        self.handle = opened
    }

    deinit {
        if let h = handle {
            _ = tv_rec_wal_close(h)
            handle = nil
        }
    }

    public func append(_ fix: GPSFix) throws {
        guard let h = handle else {
            throw RideRecordingError.invalidArgument
        }
        var cFix = fix.cValue
        let status = tv_rec_wal_append_fix(h, &cFix)
        guard status == TV_REC_OK else {
            throw RideRecordingError(status: status)
        }
    }

    public func close() throws {
        guard let h = handle else { return }
        handle = nil
        let status = tv_rec_wal_close(h)
        guard status == TV_REC_OK else {
            throw RideRecordingError(status: status)
        }
    }

    public static func recover(path: String, gapBreakMs: UInt64 = 30_000) throws -> WALRecoveryResult {
        var raw = tv_rec_wal_recovery_t()
        let status = path.withCString { cPath in
            tv_rec_wal_recover(cPath, gapBreakMs, &raw)
        }
        defer { tv_rec_wal_recovery_free(&raw) }
        guard status == TV_REC_OK else {
            throw RideRecordingError(status: status)
        }

        var fixes: [GPSFix] = []
        if let base = raw.fixes, raw.fix_count > 0 {
            let buffer = UnsafeBufferPointer(start: base, count: raw.fix_count)
            fixes = buffer.map { GPSFix(cValue: $0) }
        }
        return WALRecoveryResult(
            fixes: fixes,
            formatVersion: raw.format_version,
            droppedCorruptTail: raw.dropped_corrupt_tail != 0,
            segmentCount: raw.segment_count,
            gapBreakCount: raw.gap_break_count,
            truncatedTailBytes: raw.truncated_tail_bytes
        )
    }
}

public enum RideRecordingABI {
    public static var version: UInt32 {
        tv_rec_abi_version()
    }

    public static var h3MajorPin: UInt32 {
        tv_rec_h3_pin_major()
    }

    public static func allocateZeroedByteCount(_ count: Int) -> Int? {
        guard count > 0 else { return nil }
        var buf = tv_rec_buffer_t(data: nil, len: 0)
        let status = tv_rec_buffer_alloc(count, &buf)
        guard status == TV_REC_OK else { return nil }
        defer { tv_rec_buffer_free(&buf) }
        return buf.len
    }

    public static func classifySegments(
        fixes: [GPSFix],
        elevationProvider: ((Double, Double) -> Double?)? = nil
    ) throws -> AntiCheatResult {
        let cFixes = fixes.map { $0.cValue }
        var raw = tv_rec_anticheat_result_t()
        defer { tv_rec_anticheat_result_free(&raw) }

        let status: tv_rec_status_t
        if let provider = elevationProvider {
            final class Box {
                let fn: (Double, Double) -> Double?
                init(_ fn: @escaping (Double, Double) -> Double?) { self.fn = fn }
            }
            let box = Box(provider)
            status = cFixes.withUnsafeBufferPointer { buf in
                withExtendedLifetime(box) {
                    let ctx = Unmanaged.passUnretained(box).toOpaque()
                    let trampoline: tv_rec_elevation_fn = { lat, lon, rawCtx, outElev in
                        guard let rawCtx = rawCtx, let outElev = outElev else { return 0 }
                        let b = Unmanaged<Box>.fromOpaque(rawCtx).takeUnretainedValue()
                        if let elev = b.fn(lat, lon) {
                            outElev.pointee = elev
                            return 1
                        }
                        return 0
                    }
                    return tv_rec_classify_segments(buf.baseAddress, buf.count, trampoline, ctx, &raw)
                }
            }
        } else {
            status = cFixes.withUnsafeBufferPointer { buf in
                tv_rec_classify_segments(buf.baseAddress, buf.count, nil, nil, &raw)
            }
        }

        guard status == TV_REC_OK else {
            throw RideRecordingError(status: status)
        }

        var segments: [ClassifiedSegment] = []
        if let base = raw.segments, raw.segment_count > 0 {
            let buf = UnsafeBufferPointer(start: base, count: raw.segment_count)
            segments = buf.map { seg in
                ClassifiedSegment(
                    startIndex: seg.start_index,
                    endIndex: seg.end_index,
                    outputSegmentId: seg.output_segment_id,
                    classification: SegmentClassification(rawValue: seg.classification.rawValue) ?? .clean,
                    maxSpeedKmh: seg.max_speed_kmh,
                    averageGradePercent: seg.avg_grade_pct,
                    distanceMeters: seg.distance_m,
                    durationMs: seg.duration_ms,
                    needsInterpolation: seg.needs_interpolation != 0
                )
            }
        }

        var discarded: [Bool] = []
        if let base = raw.point_discarded, raw.point_count > 0 {
            let buf = UnsafeBufferPointer(start: base, count: raw.point_count)
            discarded = buf.map { $0 != 0 }
        }

        return AntiCheatResult(
            segments: segments,
            pointDiscarded: discarded,
            suspectedMotorizedCount: raw.suspected_motorized_count,
            teleportBreakCount: raw.teleport_break_count,
            interpolationGapCount: raw.interpolation_gap_count,
            driftFilteredCount: raw.drift_filtered_count
        )
    }

    public static func parseFIT(_ data: Data) throws -> ParsedTrack {
        try parseTrackBytes(data, parser: tv_rec_parse_fit_bytes)
    }

    public static func parseGPX(_ data: Data) throws -> ParsedTrack {
        try parseTrackBytes(data, parser: tv_rec_parse_gpx_bytes)
    }

    public static func parseTCX(_ data: Data) throws -> ParsedTrack {
        try parseTrackBytes(data, parser: tv_rec_parse_tcx_bytes)
    }

    public static func streamZIP(
        _ data: Data,
        onEntry: (String, Data) throws -> Void
    ) throws {
        final class ZipBox {
            let fn: (String, Data) throws -> Void
            var thrownError: Error?
            init(_ fn: @escaping (String, Data) throws -> Void) { self.fn = fn }
        }
        try withoutActuallyEscaping(onEntry) { escapingEntry in
            let box = ZipBox(escapingEntry)
            let status: tv_rec_status_t = data.withUnsafeBytes { rawBuf in
                let ptr = rawBuf.bindMemory(to: UInt8.self).baseAddress
                return withExtendedLifetime(box) {
                    let ctx = Unmanaged.passUnretained(box).toOpaque()
                    let cb: tv_rec_zip_entry_fn = { info, bytes, len, rawCtx in
                        guard let info = info, let cPath = info.pointee.path, let rawCtx = rawCtx else {
                            return TV_REC_ERR_INVALID_ARG
                        }
                        let b = Unmanaged<ZipBox>.fromOpaque(rawCtx).takeUnretainedValue()
                        let path = String(cString: cPath)
                        let payload = (bytes != nil && len > 0) ? Data(bytes: bytes!, count: len) : Data()
                        do {
                            try b.fn(path, payload)
                            return TV_REC_OK
                        } catch {
                            b.thrownError = error
                            return TV_REC_ERR_IO
                        }
                    }
                    return tv_rec_stream_zip_bytes(ptr, rawBuf.count, cb, ctx)
                }
            }
            if let thrown = box.thrownError {
                throw thrown
            }
            guard status == TV_REC_OK else {
                throw RideRecordingError(status: status)
            }
        }
    }

    public static func encodeCellset(_ cellIds: [UInt64]) throws -> Data {
        var outBuf = tv_rec_buffer_t(data: nil, len: 0)
        let status = cellIds.withUnsafeBufferPointer { buf in
            tv_rec_cellset_encode(buf.baseAddress, buf.count, &outBuf)
        }
        defer { tv_rec_buffer_free(&outBuf) }
        guard status == TV_REC_OK, let ptr = outBuf.data else {
            throw RideRecordingError(status: status)
        }
        return Data(bytes: ptr, count: outBuf.len)
    }

    public static func decodeCellset(_ data: Data) throws -> (h3Major: UInt8, cellIds: [UInt64]) {
        var h3Major: UInt8 = 0
        var rawIds: UnsafeMutablePointer<UInt64>?
        var count: Int = 0
        let status: tv_rec_status_t = data.withUnsafeBytes { rawBuf in
            let ptr = rawBuf.bindMemory(to: UInt8.self).baseAddress
            return tv_rec_cellset_decode(ptr, rawBuf.count, &h3Major, &rawIds, &count)
        }
        defer { tv_rec_cellset_free(rawIds) }
        guard status == TV_REC_OK else {
            throw RideRecordingError(status: status)
        }
        var ids: [UInt64] = []
        if let base = rawIds, count > 0 {
            ids = Array(UnsafeBufferPointer(start: base, count: count))
        }
        return (h3Major, ids)
    }

    public static func clipCircles(
        points: [GPSFix],
        circles: [ClipCircle],
        seed: UInt64,
        minTrimMeters: Double = 50.0,
        maxTrimMeters: Double = 150.0
    ) throws -> ClippedTrack {
        let cPoints = points.map { $0.cValue }
        let cCircles = circles.map {
            tv_rec_circle_t(
                center_lat_deg: $0.centerLatitude,
                center_lon_deg: $0.centerLongitude,
                radius_m: $0.radiusMeters
            )
        }
        var cfg = tv_rec_clip_config_t(seed: seed, min_trim_m: minTrimMeters, max_trim_m: maxTrimMeters)
        var raw = tv_rec_clipped_track_t()
        defer { tv_rec_clipped_track_free(&raw) }

        let status = cPoints.withUnsafeBufferPointer { ptBuf in
            cCircles.withUnsafeBufferPointer { cBuf in
                tv_rec_clip_circles(ptBuf.baseAddress, ptBuf.count, cBuf.baseAddress, cBuf.count, &cfg, &raw)
            }
        }
        guard status == TV_REC_OK else {
            throw RideRecordingError(status: status)
        }

        var clippedPoints: [GPSFix] = []
        if let base = raw.points, raw.point_count > 0 {
            clippedPoints = UnsafeBufferPointer(start: base, count: raw.point_count).map { GPSFix(cValue: $0) }
        }
        return ClippedTrack(
            points: clippedPoints,
            segmentCount: raw.segment_count,
            appliedTrimMeters: raw.applied_trim_m
        )
    }

    private static func parseTrackBytes(
        _ data: Data,
        parser: (UnsafePointer<UInt8>?, Int, UnsafeMutablePointer<tv_rec_parsed_track_t>?) -> tv_rec_status_t
    ) throws -> ParsedTrack {
        var raw = tv_rec_parsed_track_t()
        defer { tv_rec_parsed_track_free(&raw) }

        let status: tv_rec_status_t = data.withUnsafeBytes { rawBuf in
            let ptr = rawBuf.bindMemory(to: UInt8.self).baseAddress
            return parser(ptr, rawBuf.count, &raw)
        }
        guard status == TV_REC_OK else {
            throw RideRecordingError(status: status)
        }

        var pts: [GPSFix] = []
        if let base = raw.points, raw.point_count > 0 {
            pts = UnsafeBufferPointer(start: base, count: raw.point_count).map { GPSFix(cValue: $0) }
        }

        let mfrName = withUnsafePointer(to: raw.manufacturer_name) {
            $0.withMemoryRebound(to: CChar.self, capacity: 64) { String(cString: $0) }
        }
        let prodName = withUnsafePointer(to: raw.product_name) {
            $0.withMemoryRebound(to: CChar.self, capacity: 64) { String(cString: $0) }
        }
        let trkName = withUnsafePointer(to: raw.track_name) {
            $0.withMemoryRebound(to: CChar.self, capacity: 128) { String(cString: $0) }
        }

        return ParsedTrack(
            points: pts,
            format: ImportFormat(rawValue: raw.format.rawValue) ?? .unknown,
            sportType: raw.sport_type,
            manufacturerId: raw.manufacturer_id,
            productId: raw.product_id,
            manufacturerName: mfrName,
            productName: prodName,
            trackName: trkName
        )
    }
}
