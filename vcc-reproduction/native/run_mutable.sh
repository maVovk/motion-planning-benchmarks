#!/usr/bin/env bash
# Build the native experiment and run preparation, correctness checks and measurements.
set -euo pipefail

start_dir=$PWD
cd "$(dirname "$0")/.."
if (( $# > 2 )); then
    echo "Usage: native/run_mutable.sh [output-directory] [full|smoke]" >&2
    exit 2
fi
profile=${2:-full}
case "$profile" in
    full) flags=() ;;
    smoke) flags=(--smoke) ;;
    *) echo "Choose full or smoke" >&2; exit 2 ;;
esac
out=${1:-}
if [[ -z "$out" ]]; then
    out=$(mktemp -d "$PWD/native/results.mutable.XXXXXXXX")
elif [[ "$out" != /* ]]; then
    out="$start_dir/$out"
fi
mkdir -p "$out"
if [[ -e "$out/commands.log" || -e "$out/data/viewer_manifest.json" || -e "$out/timing/results.csv" ]]; then
    echo "Choose a fresh output directory to keep the previous run intact" >&2
    exit 2
fi

export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
reference=038145d52fc4d05e03f04d7679ee8d2358e7529e
sha=$(git rev-parse HEAD)
build=${VCC_MUTABLE_BUILD:-native/build-mutable}
experiment="${VCC_MUTABLE_EXPERIMENT:-all}"
selection=()
if [[ -n "${VCC_MUTABLE_SELECTION:-}" ]]; then
    selection=(--select "$VCC_MUTABLE_SELECTION")
fi
pin=()
if command -v taskset >/dev/null && [[ -r /proc/self/status ]]; then
    cpu=${VCC_MUTABLE_CPU:-$(awk '/^Cpus_allowed_list:/ {split($2, a, /[-,]/); print a[1]}' /proc/self/status)}
    pin=(taskset -c "$cpu")
fi
{
    echo "Checkout SHA $sha"
    echo "Reference SHA $reference"
    git status --short --branch
    git diff --stat "$reference" HEAD --
    git diff --stat
    if command -v sha256sum >/dev/null; then
        sha256sum native/CMakeLists.txt native/run_mutable.sh native/mutable/*.cpp native/mutable/*.hh native/mutable/config.json
    elif command -v shasum >/dev/null; then
        shasum -a 256 native/CMakeLists.txt native/run_mutable.sh native/mutable/*.cpp native/mutable/*.hh native/mutable/config.json
    fi
    uname -a
    if command -v lscpu >/dev/null; then
        lscpu
    elif command -v sysctl >/dev/null; then
        sysctl -n machdep.cpu.brand_string || true
    fi
    echo "CPU affinity ${pin[*]:-unavailable}"
} > "$out/system.log"

run() {
    printf '%q ' "$@" >> "$out/commands.log"
    printf '\n' >> "$out/commands.log"
    "$@"
}
cmake_flags=(-DCMAKE_BUILD_TYPE=Release -DVCC_BUILD_MUTABLE=ON)
if [[ -n "${VAMP_DEPS:-}" ]]; then
    cmake_flags+=("-DVAMP_DEPS=$VAMP_DEPS")
fi
run cmake -S native -B "$build" "${cmake_flags[@]}"
run cmake --build "$build" --target mutable_cloud --parallel "${VCC_MUTABLE_JOBS:-2}"
run ctest --test-dir "$build" --output-on-failure
bin="$build/mutable_cloud"
run "$bin" export pointcloud-diversity/manifest.json native/mutable/config.json "$out/data" "$sha" --controls
run "$bin" check "$out/data"
if [[ "$experiment" == all && "$profile" == full ]]; then
    run "${pin[@]}" "$bin" run "$out/data" "$out/pilot" E0
fi
run "${pin[@]}" "$bin" run "$out/data" "$out/timing" "$experiment" "${flags[@]}" "${selection[@]}"
run "$bin" aggregate "$out/timing"
if [[ "$experiment" == all && "$profile" == full ]]; then
    if [[ -z "${VCC_MUTABLE_SELECTION:-}" ]]; then
        run "${pin[@]}" "$bin" adaptive "$out/data" "$out/timing" "$out/adaptive"
        run "$bin" aggregate "$out/adaptive"
    fi
    for method in CAPT MVT A B-lazy-16 B-eager; do
        run "${pin[@]}" "$bin" rss "$out/data" "$out/rss/$method" ur5/sweep "$method"
    done
fi
echo "Results in $out"
