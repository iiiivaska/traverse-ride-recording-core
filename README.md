# `ride-recording-core`

Autonomous C++20 / C11 ABI SDK for durable 1Hz append-only GPS WAL recording,
DEM-aware segment anomaly classification, clean-room FIT/GPX/TCX/streaming ZIP
parsing, spatial grid delta-varint encoding, and geometric circle clipping.

- **Zero routing engine dependency**: compiles cleanly without Valhalla, Boost, or Protobuf.
- **Dual-mode CMake**: builds standalone (`TRAVERSE_UNIFIED_BUILD=OFF`) or as an `OBJECT` library (`traverse_ride_recording_obj`) for unified host linking (`TRAVERSE_UNIFIED_BUILD=ON`).
- **Sanitizers & Fuzzing**: supports `-DTV_REC_ENABLE_ASAN=ON` (`ASan`/`UBSan`) and `-DTV_REC_ENABLE_LIBFUZZER=ON` (`fuzz/fuzz_parsers.cpp`).
- **SwiftPM & Gradle**: root `Package.swift` (source distribution) and standalone `settings.gradle.kts` with `NativeLoader` indirection.

## Standalone Build, Unit Tests & ASan/UBSan

```bash
cmake -S . -B build -DTRAVERSE_UNIFIED_BUILD=OFF -DTV_REC_ENABLE_ASAN=ON
cmake --build build
ctest --test-dir build --output-on-failure
```

## SwiftPM Verification (macOS / iOS)

```bash
swift test
```
