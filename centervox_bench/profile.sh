set -eu
perf=${PERF:-/usr/lib/linux-tools/6.8.0-155-generic/perf}
mkdir -p profiles
pipes=$(mktemp -d)
mkfifo "$pipes"/{ctl,ack}
exec 3<>"$pipes/ctl" 4<>"$pipes/ack"
unlink "$pipes/ctl"
unlink "$pipes/ack"
rmdir "$pipes"
for m in ${METHODS:-H0 H1 F0 F1 D G V HF B}; do
  p=profiles/$m
  args=(-D -1 --control=fd:3,4)
  binary=./measure
  if [[ $m == HF ]]; then binary=./pipeline; fi
  run=("$binary" profile 31 "$m" all/*.bin)
  taskset -c 0 "$perf" stat "${args[@]}" -x, -e cycles:u,instructions:u,branch-misses:u,cache-misses:u -o "$p.stat" "${run[@]}" > "$p.sum"
  taskset -c 0 "$perf" record "${args[@]}" -e cycles:u -c 500003 -o "$p.data" "${run[@]}" > "$p.record.sum"
  cmp profiles/H0.sum "$p.sum"
  cmp "$p.sum" "$p.record.sum"
  "$perf" report --stdio -i "$p.data" --no-children --percent-limit 0.1 > "$p.txt"
done
