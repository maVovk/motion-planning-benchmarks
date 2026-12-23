set -eu
clang++ -std=c++17 -O1 -g -march=native -ffp-contract=off -fno-fast-math -fsanitize=address,undefined -fno-sanitize-recover=all measure.cpp -o sanitize
ASAN_OPTIONS=detect_leaks=0 ./sanitize change 31 H0,H1,F0,F1,D,G,V,B all/*scene0001.bin > check.csv
