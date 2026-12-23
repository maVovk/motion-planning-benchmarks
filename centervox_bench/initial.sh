set -eu
export OPENBLAS_NUM_THREADS=1
python3 prepare.py ../vcc-reproduction/vamp-vcc
test "$(find all -name '*.bin' | wc -l)" = 700
clang++ -std=c++17 -O3 -march=native -ffp-contract=off -fno-fast-math benchmark.cpp -o bench
taskset -c 0 ./bench all/*.bin > initial.csv 2> initial.log
test ! -s initial.log
test "$(wc -l <initial.csv)" = 701
