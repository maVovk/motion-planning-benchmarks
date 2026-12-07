cmake_minimum_required(VERSION 3.22)
project(collision_manager_comparison LANGUAGES C CXX)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(POLICY CMP0167)
  cmake_policy(SET CMP0167 NEW)
endif()
find_package(coal 3 CONFIG REQUIRED)

include(FetchContent)

find_package(benchmark CONFIG QUIET)
if(NOT TARGET benchmark::benchmark)
  set(BENCHMARK_ENABLE_TESTING OFF)
  set(BENCHMARK_ENABLE_INSTALL OFF)
  FetchContent_Declare(
    google_benchmark
    GIT_REPOSITORY https://github.com/google/benchmark.git
    GIT_TAG v1.9.4
    GIT_SHALLOW TRUE)
  FetchContent_MakeAvailable(google_benchmark)
endif()

set(VAMP_BUILD_PYTHON_BINDINGS OFF)
set(VAMP_INSTALL_CPP_LIBRARY OFF)
set(VAMP_BUILD_TESTS OFF)
set(VAMP_LTO OFF)
FetchContent_Declare(
  vamp
  GIT_REPOSITORY https://github.com/KavrakiLab/vamp.git
  GIT_TAG 27cb9b66ebd8d101ce88d330f3b028398afc1cfa)
FetchContent_MakeAvailable(vamp)

add_executable(collision_manager_comparison main.cpp)
target_compile_features(collision_manager_comparison PRIVATE cxx_std_20)
set_target_properties(collision_manager_comparison PROPERTIES CXX_EXTENSIONS OFF)
target_link_libraries(
  collision_manager_comparison PRIVATE benchmark::benchmark coal::coal vamp::vamp)

# VAMP's header-only collision code needs SIMD flags on x86-64.
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64)$")
  target_compile_options(collision_manager_comparison PRIVATE -mavx2 -mfma -march=native)
  message(STATUS "Compiled with -mavx2 -mfma -march=native")
else()
  message(WARNING "Results could be worse, AVX flags wasn't set")
endif()
