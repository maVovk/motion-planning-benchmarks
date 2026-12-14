#!/usr/bin/env bash
# Build and run all six static comparisons, keeping the Python results intact.
set -euo pipefail
cd "$(dirname "$0")/.."
cpu=${1:-$(awk '/^Cpus_allowed_list:/ {split($2, a, /[-,]/); print a[1]}' /proc/self/status)}
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
cmake -S native -B native/build -DCMAKE_BUILD_TYPE=Release
cmake --build native/build
out=$(mktemp -d native/results.XXXXXXXX)
echo "Writing $out"
for robot in ur5 panda fetch; do
    echo "Exporting $robot"
    .venv/bin/python native/export.py "$robot" "$out/input.bin"
    for method in capt mvt; do
        echo "Running $robot $method"
        taskset -c "$cpu" native/build/benchmark "$out/input.bin" "$method" "$out/$robot-$method.csv"
    done
    rm -- "$out/input.bin"
done
.venv/bin/python summarize.py "$out"
