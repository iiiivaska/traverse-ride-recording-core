add_executable(ride_recording_demo
    main.cpp
)

target_link_libraries(ride_recording_demo PRIVATE traverse_ride_recording_core)
target_compile_features(ride_recording_demo PRIVATE cxx_std_20)

if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|AppleClang|GNU")
    target_compile_options(ride_recording_demo PRIVATE -Wall -Wextra -Wpedantic)
    if(TV_REC_ENABLE_ASAN)
        target_compile_options(ride_recording_demo PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
        target_link_options(ride_recording_demo PRIVATE -fsanitize=address,undefined)
    elseif(TV_REC_ENABLE_TSAN)
        target_compile_options(ride_recording_demo PRIVATE -fsanitize=thread -fno-omit-frame-pointer)
        target_link_options(ride_recording_demo PRIVATE -fsanitize=thread)
    endif()
endif()

add_test(
    NAME ride_recording_demo_smoke
    COMMAND ride_recording_demo "${CMAKE_SOURCE_DIR}/fixtures/synthetic_berlin_loop.gpx"
)
