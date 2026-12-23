set -eu
perf=${PERF:-/usr/lib/linux-tools/6.8.0-155-generic/perf}
mkdir -p flamegraphs
for m in stock regular compact lists; do
    p=flamegraphs/$m
    "$perf" record -k mono -e cycles:u -c 2000003 --call-graph dwarf,8192 -o "$p.data" -- bash run.sh trace_calls.py "$m" >"$p.hashes"
    cmp flamegraphs/stock.hashes "$p.hashes"
done
