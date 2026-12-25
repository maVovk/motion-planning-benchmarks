set -eu
bash build.sh
bash run.sh bench.py
bash run.sh stages.py
bash run.sh regular.py
bash run.sh check.py
bash run.sh experiment.py
bash run.sh -c "from bench import run; from regular import lists; run([lists],1,'lists.csv')"
bash run.sh compare.py
if [[ ${1:-} == --timings ]]; then exit 0; fi
bash sanitize.sh
bash profiles.sh
bash archive.sh
