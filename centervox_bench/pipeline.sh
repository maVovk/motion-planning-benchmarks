set -eu
vcc=../vcc-reproduction/vamp-vcc
clang++ -std=c++17 -O3 -march=native -ffp-contract=off -fno-fast-math -DPIPELINE -I"$vcc/src/impl" -I/usr/include/eigen3 measure.cpp -o pipeline
taskset -c 0 ./pipeline change 31 H0,HF,H1,V all/*.bin > pipeline.csv 2> pipeline.log
test ! -s pipeline.log
