find_package(Threads REQUIRED)

function(tv_rec_add_unit_test target_name source_file)
    add_executable(${target_name} ${source_file})
    target_link_libraries(${target_name} PRIVATE traverse_ride_recording_core Threads::Threads)
    target_compile_features(${target_name} PRIVATE cxx_std_20)
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|AppleClang|GNU")
        target_compile_options(${target_name} PRIVATE -Wall -Wextra -Wpedantic)
        if(TV_REC_ENABLE_ASAN)
            target_compile_options(${target_name} PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
            target_link_options(${target_name} PRIVATE -fsanitize=address,undefined)
        elseif(TV_REC_ENABLE_TSAN)
            target_compile_options(${target_name} PRIVATE -fsanitize=thread -fno-omit-frame-pointer)
            target_link_options(${target_name} PRIVATE -fsanitize=thread)
        endif()
    endif()
endfunction()

tv_rec_add_unit_test(test_wal test_wal.cpp)
add_test(
    NAME test_wal
    COMMAND test_wal "${CMAKE_SOURCE_DIR}/fixtures/wal_v1_golden.bin"
)

tv_rec_add_unit_test(test_anticheat test_anticheat.cpp)
add_test(NAME test_anticheat COMMAND test_anticheat)

tv_rec_add_unit_test(test_parsers test_parsers.cpp)
add_test(
    NAME test_parsers
    COMMAND test_parsers "${CMAKE_SOURCE_DIR}/fixtures/synthetic_berlin_loop.gpx"
)

tv_rec_add_unit_test(test_cellset_and_clip test_cellset_and_clip.cpp)
add_test(
    NAME test_cellset_and_clip
    COMMAND test_cellset_and_clip "${CMAKE_SOURCE_DIR}/fixtures/hexset_v1_golden.bin"
)

tv_rec_add_unit_test(test_rec_log test_rec_log.cpp)
add_test(NAME test_rec_log COMMAND test_rec_log)

add_executable(test_rec_log_macro
    test_rec_log_macro.cpp
    $<TARGET_OBJECTS:traverse_ride_recording_obj>
)
target_include_directories(test_rec_log_macro PRIVATE
    "${CMAKE_SOURCE_DIR}/include"
    "${CMAKE_SOURCE_DIR}/src"
)
target_compile_features(test_rec_log_macro PRIVATE cxx_std_20)
if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|AppleClang|GNU")
    target_compile_options(test_rec_log_macro PRIVATE -Wall -Wextra -Wpedantic)
    if(TV_REC_ENABLE_ASAN)
        target_compile_options(test_rec_log_macro PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
        target_link_options(test_rec_log_macro PRIVATE -fsanitize=address,undefined)
    elseif(TV_REC_ENABLE_TSAN)
        target_compile_options(test_rec_log_macro PRIVATE -fsanitize=thread -fno-omit-frame-pointer)
        target_link_options(test_rec_log_macro PRIVATE -fsanitize=thread)
    endif()
endif()
add_test(NAME test_rec_log_macro COMMAND test_rec_log_macro)

add_executable(fuzz_parsers_smoke
    "${CMAKE_SOURCE_DIR}/fuzz/fuzz_parsers.cpp"
    $<TARGET_OBJECTS:traverse_ride_recording_obj>
)
target_include_directories(fuzz_parsers_smoke PRIVATE "${CMAKE_SOURCE_DIR}/include" "${CMAKE_SOURCE_DIR}/src")
if(TV_REC_ENABLE_LIBFUZZER)
    target_compile_definitions(fuzz_parsers_smoke PRIVATE TV_REC_HAS_LIBFUZZER=1)
endif()
target_compile_features(fuzz_parsers_smoke PRIVATE cxx_std_20)
if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|AppleClang|GNU")
    target_compile_options(fuzz_parsers_smoke PRIVATE -Wall -Wextra -Wpedantic)
    if(TV_REC_ENABLE_ASAN)
        target_compile_options(fuzz_parsers_smoke PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
        target_link_options(fuzz_parsers_smoke PRIVATE -fsanitize=address,undefined)
    elseif(TV_REC_ENABLE_TSAN)
        target_compile_options(fuzz_parsers_smoke PRIVATE -fsanitize=thread -fno-omit-frame-pointer)
        target_link_options(fuzz_parsers_smoke PRIVATE -fsanitize=thread)
    endif()
    if(TV_REC_ENABLE_LIBFUZZER)
        target_compile_options(fuzz_parsers_smoke PRIVATE -fsanitize=fuzzer)
        target_link_options(fuzz_parsers_smoke PRIVATE -fsanitize=fuzzer)
    endif()
endif()
if(NOT TV_REC_ENABLE_LIBFUZZER)
    add_test(NAME fuzz_parsers_smoke COMMAND fuzz_parsers_smoke)
    find_package(Python3 COMPONENTS Interpreter QUIET)
    if(Python3_FOUND)
        set(TV_REC_SEED_CORPUS_DIR "${CMAKE_CURRENT_BINARY_DIR}/seed_corpus")
        add_test(
            NAME fuzz_parsers_seed_corpus_replay
            COMMAND "${Python3_EXECUTABLE}" -c
                "import subprocess, sys; subprocess.run([sys.executable, sys.argv[1], sys.argv[2]], check=True); subprocess.run([sys.argv[3], sys.argv[2]], check=True)"
                "${CMAKE_SOURCE_DIR}/fuzz/seed_corpus.py"
                "${TV_REC_SEED_CORPUS_DIR}"
                "$<TARGET_FILE:fuzz_parsers_smoke>"
        )
    endif()
endif()
tv_rec_add_unit_test(tv_rec_test_h3 test_h3.cpp)
add_test(NAME tv_rec_test_h3 COMMAND tv_rec_test_h3)
tv_rec_add_unit_test(test_zstd test_zstd.cpp)
add_test(NAME test_zstd COMMAND test_zstd)
