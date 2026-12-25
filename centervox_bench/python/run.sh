set -eu
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
LD_PRELOAD=$(g++ -print-file-name=libstdc++.so.6) taskset -c 0 ../../vcc-reproduction/.venv/bin/python "$@"
