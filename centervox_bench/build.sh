set -eu
clang++ -std=c++17 -O3 -march=native -ffp-contract=off -fno-fast-math -g -Rpass=loop-vectorize measure.cpp -o measure 2>vector.log || { cat vector.log; exit 1; }
