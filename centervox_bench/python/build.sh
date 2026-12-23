set -eu
(cd .. && python3 prepare.py ../vcc-reproduction/vamp-vcc --headers-only)
vcc=../../vcc-reproduction/vamp-vcc
build=$vcc/build/cp312-abi3-linux_x86_64
deps=$build/_deps
inc=$(sed -n 's/^Python_INCLUDE_DIR:PATH=//p' "$build/CMakeCache.txt")
g++ -Wno-ignored-attributes -std=c++17 -O3 -march=native -fno-math-errno -fno-signed-zeros -fno-trapping-math -fno-rounding-math -ffp-contract=fast -fno-associative-math -DNDEBUG -fPIC -shared \
    -fvisibility=hidden -DPy_LIMITED_API=0x030C0000 -I"$inc" -I"$deps/nanobind-src/include" \
    -I"$vcc/src/impl" -I/usr/include/eigen3 -I"$deps/pdqsort-src" -I"$deps/nigh-src/src" \
    -I"$deps/simdxorshift-src/include" extension.cpp "$build/libnanobind-static-abi3.a" -o cv_ext.so
