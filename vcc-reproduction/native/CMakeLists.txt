cmake_minimum_required(VERSION 3.16)
project(vcc_benchmark LANGUAGES CXX)
find_package(Eigen3 REQUIRED)
file(GLOB deps LIST_DIRECTORIES true "${CMAKE_CURRENT_SOURCE_DIR}/../vamp-vcc/build/*/_deps")
set(VAMP_DEPS "${deps}" CACHE PATH "VAMP build's populated _deps directory")
if(NOT EXISTS "${VAMP_DEPS}/pdqsort-src/pdqsort.h")
    message(FATAL_ERROR "Set VAMP_DEPS to the _deps directory of a built vamp-vcc checkout")
endif()
add_executable(benchmark benchmark.cpp)
target_compile_features(benchmark PRIVATE cxx_std_17)
target_include_directories(benchmark PRIVATE ../vamp-vcc/src/impl
    ${VAMP_DEPS}/pdqsort-src ${VAMP_DEPS}/nigh-src/src ${VAMP_DEPS}/simdxorshift-src/include)
target_link_libraries(benchmark PRIVATE Eigen3::Eigen)
target_compile_options(benchmark PRIVATE -march=native -Wno-ignored-attributes
    -fno-math-errno -fno-signed-zeros -fno-trapping-math -fno-rounding-math
    -ffp-contract=fast -fassociative-math)
