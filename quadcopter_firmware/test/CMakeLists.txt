# Filter native unit tests (MedianFilter + ExtendedKalmanFilter)

cmake_minimum_required(VERSION 3.14)
project(FilterNativeTests LANGUAGES CXX)

# C++20 required by the Matrix component (concepts)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Add compiler-specific flags to ensure standard library is found
if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -stdlib=libc++")
endif()

# --- Testing Setup (GTest via FetchContent) ---
enable_testing()
include(FetchContent)

FetchContent_Declare(
  googletest
  URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.zip
  DOWNLOAD_EXTRACT_TIMESTAMP true
)
FetchContent_MakeAvailable(googletest)

# --- Define the Test Executable ---
include(GoogleTest) # Provides gtest_discover_tests

add_executable(median_filter_tests
    test_median_filter.cpp
    ../main/Filters/MedianFilter.cpp
)

# --- Link Dependencies ---

# Add the include directories for MedianFilter headers
target_include_directories(median_filter_tests PRIVATE
    ../main
    ../main/Filters
)

# Define MATLAB_SIM to avoid ESP-specific code
target_compile_definitions(median_filter_tests PRIVATE MATLAB_SIM)

# Link the test executables against GTest
target_link_libraries(median_filter_tests PRIVATE
    GTest::gtest
    GTest::gtest_main
)

# --- ExtendedKalmanFilter Tests ---
add_executable(ekf_tests
    test_extended_kalman_filter.cpp
    ../main/Filters/ExtendedKalmanFilter.cpp
    ../main/Filters/GPSLocalFrame.cpp
)

target_include_directories(ekf_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}   # test-local Logger.h mock shadows the firmware logger
    ../main
    ../main/Filters
    ../components/Matrix/include
)

target_compile_definitions(ekf_tests PRIVATE MATLAB_SIM)

target_link_libraries(ekf_tests PRIVATE
    GTest::gtest
    GTest::gtest_main
)

# --- Quadcopter controller / Alt-Hold tests ---
add_executable(controller_tests
    test_quadcopter_controller.cpp
    ../components/MicroQuad/src/QuadcopterController.cpp
    ../components/MicroQuad/src/PIDController.cpp
)

target_include_directories(controller_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}  # test-local Logger.h mock
    ../components/MicroQuad/include
)

target_compile_definitions(controller_tests PRIVATE MATLAB_SIM)

target_link_libraries(controller_tests PRIVATE
    GTest::gtest
    GTest::gtest_main
)

# --- Discover Tests ---
gtest_discover_tests(median_filter_tests)
gtest_discover_tests(ekf_tests)
gtest_discover_tests(controller_tests)

message(STATUS "Filter test project configured. Sources referenced from: ${CMAKE_CURRENT_SOURCE_DIR}/../main")
message(STATUS "Run tests from build directory using 'ctest'")
