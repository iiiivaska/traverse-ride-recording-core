// swift-tools-version: 5.9
import PackageDescription

let package = Package(
    name: "TraVerseRideRecordingCore",
    platforms: [
        .iOS(.v16),
        .macOS(.v13),
    ],
    products: [
        .library(
            name: "RideRecordingCore",
            targets: ["RideRecordingCore"]
        ),
    ],
    targets: [
        .target(
            name: "CRideRecordingCore",
            path: ".",
            exclude: [
                "ios",
                "android",
                "examples",
                "exports",
                "fixtures",
                "tests",
                "fuzz",
                ".github",
                ".gitattributes",
                "CMakeLists.txt",
                "settings.gradle.kts",
                "build.gradle.kts",
                "publish-manifest.json",
                "README.md",
                "API.md",
                "CHANGELOG.md",
                "LICENSE",
                "THIRD_PARTY_NOTICES.md",
                "vendor/h3/lib",
            ],
            sources: [
                "src/rec_core.cpp",
                "src/rec_log.cpp",
                "src/wal.cpp",
                "src/anticheat.cpp",
                "src/inflate.cpp",
                "src/parsers.cpp",
                "src/cellset.cpp",
                "src/h3.cpp",
                "src/mobile.cpp",
                "src/zstd_decode.cpp",
                // WHY: h3_spm_*.c wrap vendor/h3/lib/*.c in #pragma GCC visibility push(hidden)
                // (equivalent to -fvisibility=hidden without .unsafeFlags, keeping SemVer tag consumers valid).
                "src/h3_spm_core.c",
                "src/h3_spm_vertex.c",
                "src/circle_clip.cpp",
            ],
            publicHeadersPath: "include",
            cSettings: [
                .headerSearchPath("vendor/h3/include"),
                .headerSearchPath("vendor/h3/lib"),
            ],
            cxxSettings: [
                .headerSearchPath("include"),
                .headerSearchPath("src"),
                .headerSearchPath("vendor/h3/include"),
            ]
        ),
        .target(
            name: "RideRecordingCore",
            dependencies: ["CRideRecordingCore"],
            path: "ios/Sources/RideRecordingCore"
        ),
        .testTarget(
            name: "RideRecordingCoreTests",
            dependencies: ["RideRecordingCore"],
            path: "ios/Tests/RideRecordingCoreTests"
        ),
    ],
    cxxLanguageStandard: .cxx20
)
