set -eu
for mode in warm change; do
  taskset -c 0 ./measure "$mode" 31 "$2" all/*.bin > "$1-$mode.csv" 2> "$1-$mode.log"
  test ! -s "$1-$mode.log"
done
