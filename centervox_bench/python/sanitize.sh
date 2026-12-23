set -eu
clang++ -O1 -g -march=native -std=c++17 -ffp-contract=off -fno-fast-math \
   -fsanitize=address,undefined -fno-sanitize-recover=all compact_test.cpp -o compact_test
ASAN_OPTIONS=detect_leaks=0 ./compact_test
