#!/usr/bin/env bash
set -euo pipefail

cd -- "$(dirname -- "$0")"
python=.venv/bin/python
cpu=${1:-$(awk '/^Cpus_allowed_list:/ {split($2, cpus, /[-,]/); print cpus[1]}' /proc/self/status)}
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1

mkdir -p results
for robot in ur5 panda fetch; do
    dataset="vamp-vcc/resources/$robot/problems.pkl"
    if [[ ! -s "$dataset" ]]; then
        "$python" vamp-vcc/resources/problem_tar_to_pkl_json.py --robot "$robot" > "results/$robot-prepare.log" 2>&1
    fi
    for method in capt mvt; do
        output="results/$robot-$method.csv"
        if [[ ! -s "$output" ]]; then
            taskset -c "$cpu" "$python" benchmark.py "$robot" "$method" "$output.partial"
            mv -- "$output.partial" "$output"
        fi
    done
done
"$python" summarize.py
