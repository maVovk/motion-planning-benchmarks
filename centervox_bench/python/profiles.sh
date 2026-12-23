set -eu
perf=${PERF:-/usr/lib/linux-tools/6.8.0-155-generic/perf}
mkdir -p profiles
for m in stock regular compact; do
    "$perf" record -e cycles:u -c 1000003 -o "profiles/$m.data" -- bash run.sh sample_perf.py "$m" >"profiles/$m.count"
    "$perf" report --stdio --no-children --percent-limit 0.3 -i "profiles/$m.data" >"profiles/$m.txt"
    cmp profiles/stock.count "profiles/$m.count"
done
