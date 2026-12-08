cmake_minimum_required(VERSION 3.22)

project(TraVerseRideRecordingCore
    VERSION 1.0.0
    DESCRIPTION "Autonomous C++20/C11 GPS WAL recording, clean-room import parsers, H3 v4 codec, and circle clip SDK"
    LANGUAGES C CXX
)

option(TRAVERSE_UNIFIED_BUILD "Build as OBJECT library for unified TraVerseNativeCore linking" OFF)
option(TV_REC_BUILD_DEMO "Build standalone demo smoke application" ON)
option(TV_REC_BUILD_TESTS "Build standalone C++20 unit test suite" ON)
option(TV_REC_ENABLE_ASAN "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)
option(TV_REC_ENABLE_TSAN "Enable ThreadSanitizer (mutually exclusive with ASan and libFuzzer)" OFF)
option(TV_REC_ENABLE_LIBFUZZER "Build libFuzzer parser harness target" OFF)

if(TV_REC_ENABLE_TSAN AND (TV_REC_ENABLE_ASAN OR TV_REC_ENABLE_LIBFUZZER))
    message(FATAL_ERROR "TV_REC_ENABLE_TSAN cannot be combined with TV_REC_ENABLE_ASAN or TV_REC_ENABLE_LIBFUZZER")
endif()

if(COMMAND traverse_verify_h3_pin)
    traverse_verify_h3_pin("ride-recording-core" 4)
endif()

file(STRINGS "vendor/h3/VERSION" vendor_h3_version LIMIT_COUNT 1)
if(DEFINED TRAVERSE_DEP_H3_VERSION AND NOT vendor_h3_version STREQUAL TRAVERSE_DEP_H3_VERSION)
    message(FATAL_ERROR "Vendored H3 version differs from the unified dependency lock")
endif()
file(GLOB h3_sources CONFIGURE_DEPENDS "vendor/h3/lib/*.c")
add_library(traverse_ride_recording_obj OBJECT
    ${h3_sources}
    src/h3.cpp
    src/mobile.cpp
    src/rec_core.cpp
    src/rec_log.cpp
    src/wal.cpp
    src/anticheat.cpp
    src/inflate.cpp
    src/zstd_decode.cpp
    src/parsers.cpp
    src/cellset.cpp
    src/circle_clip.cpp
)

target_include_directories(traverse_ride_recording_obj
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
    PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/vendor/h3/include"
        "${CMAKE_CURRENT_SOURCE_DIR}/src"
)

if(COMMAND traverse_apply_unified_cpp_options)
    traverse_apply_unified_cpp_options(traverse_ride_recording_obj)
else()
    target_compile_features(traverse_ride_recording_obj PRIVATE cxx_std_20)
    set_target_properties(traverse_ride_recording_obj PROPERTIES
        CXX_STANDARD 20
        CXX_STANDARD_REQUIRED ON
        CXX_EXTENSIONS OFF
        POSITION_INDEPENDENT_CODE ON
        CXX_VISIBILITY_PRESET hidden
        C_VISIBILITY_PRESET hidden
        VISIBILITY_INLINES_HIDDEN ON
    )
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|AppleClang|GNU")
        target_compile_options(traverse_ride_recording_obj PRIVATE
            -fvisibility=hidden
            -fvisibility-inlines-hidden
            -fexceptions
            -frtti
            -Wall
            -Wextra
            -Wpedantic
        )
        if(NOT APPLE)
            target_compile_options(traverse_ride_recording_obj PRIVATE
                -ffunction-sections
                -fdata-sections
            )
        endif()
    endif()
endif()

if(TV_REC_ENABLE_ASAN AND NOT TRAVERSE_UNIFIED_BUILD)
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|AppleClang|GNU")
        target_compile_options(traverse_ride_recording_obj PRIVATE
            -fsanitize=address,undefined
            -fno-omit-frame-pointer
        )
    endif()
elseif(TV_REC_ENABLE_TSAN AND NOT TRAVERSE_UNIFIED_BUILD)
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|AppleClang|GNU")
        target_compile_options(traverse_ride_recording_obj PRIVATE
            -fsanitize=thread
            -fno-omit-frame-pointer
        )
    endif()
endif()

if(TV_REC_ENABLE_LIBFUZZER AND NOT TRAVERSE_UNIFIED_BUILD)
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|AppleClang")
        target_compile_options(traverse_ride_recording_obj PRIVATE
            -fsanitize=fuzzer-no-link
            -fno-omit-frame-pointer
        )
    else()
        message(FATAL_ERROR "TV_REC_ENABLE_LIBFUZZER=ON requires Clang")
    endif()
endif()

if(NOT TRAVERSE_UNIFIED_BUILD)
    add_library(traverse_ride_recording_core SHARED
        $<TARGET_OBJECTS:traverse_ride_recording_obj>
    )
    target_include_directories(traverse_ride_recording_core
        PUBLIC
            "${CMAKE_CURRENT_SOURCE_DIR}/include"
    )

    if(TV_REC_ENABLE_ASAN AND CMAKE_CXX_COMPILER_ID MATCHES "Clang|AppleClang|GNU")
        target_link_options(traverse_ride_recording_core PRIVATE
            -fsanitize=address,undefined
        )
    elseif(TV_REC_ENABLE_TSAN AND CMAKE_CXX_COMPILER_ID MATCHES "Clang|AppleClang|GNU")
        target_link_options(traverse_ride_recording_core PRIVATE
            -fsanitize=thread
        )
    endif()

    if(TV_REC_ENABLE_LIBFUZZER AND CMAKE_CXX_COMPILER_ID MATCHES "Clang|AppleClang")
        target_link_options(traverse_ride_recording_core PRIVATE
            -fsanitize=fuzzer-no-link
        )
    endif()

    if(APPLE AND NOT TV_REC_ENABLE_ASAN AND NOT TV_REC_ENABLE_TSAN)
        set(APPLE_EXPORTS "${CMAKE_CURRENT_SOURCE_DIR}/exports/apple_exports.txt")
        target_link_options(traverse_ride_recording_core PRIVATE
            "-Wl,-exported_symbols_list,${APPLE_EXPORTS}"
            "-Wl,-dead_strip"
        )
        set_target_properties(traverse_ride_recording_core PROPERTIES
            LINK_DEPENDS "${APPLE_EXPORTS}"
        )
    elseif(UNIX AND NOT APPLE AND NOT TV_REC_ENABLE_ASAN AND NOT TV_REC_ENABLE_TSAN)
        set(ELF_EXPORTS "${CMAKE_CURRENT_SOURCE_DIR}/exports/elf_exports.map")
        target_link_options(traverse_ride_recording_core PRIVATE
            "-Wl,--version-script=${ELF_EXPORTS}"
            "-Wl,--gc-sections"
            "-Wl,-z,max-page-size=16384"
        )
        set_target_properties(traverse_ride_recording_core PROPERTIES
            LINK_DEPENDS "${ELF_EXPORTS}"
        )
    endif()

    if(TV_REC_BUILD_DEMO OR TV_REC_BUILD_TESTS)
        enable_testing()
    endif()

    if(TV_REC_BUILD_DEMO)
        add_subdirectory(examples/demo-app)
    endif()

    if(TV_REC_BUILD_TESTS)
        add_subdirectory(tests)
    endif()
endif()
