set -euo pipefail
perf=${PERF:-/usr/lib/linux-tools/6.8.0-155-generic/perf}
fg=${FLAMEGRAPH:-$HOME/FlameGraph}
cd flamegraphs
for m in stock regular compact lists; do
    "$perf" script --no-inline --ns -i "$m.data" | python3 ../tag_stacks.py "$m.csv" |
        perl "$fg/stackcollapse-perf.pl" > "$m.folded"
    test -s "$m.folded"
    perl "$fg/flamegraph.pl" --width 1500 --hash --title "Panda / CenterVox и MVT / $m / 140 вызовов" "$m.folded" > "$m.svg"
done
for m in stock regular; do
    sed "s/^/$m;/" "$m.folded"
done | perl "$fg/flamegraph.pl" --width 1600 --hash --title "Panda / stock и regular / по 140 вызовов / общий масштаб" > comparison.svg
sed -i 's/[[:space:]]*$//' *.svg
