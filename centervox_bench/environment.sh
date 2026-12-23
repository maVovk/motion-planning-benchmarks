set -eu
uname -sr
lscpu
clang++ --version
python3 -c 'import numpy, yaml, sys; print(sys.version, numpy.__version__, yaml.__version__)'
git rev-parse HEAD
git hash-object ../vcc-reproduction/vamp-vcc/src/impl/vamp/collision/filter_centervox.hh
cat /sys/devices/system/cpu/cpu0/topology/thread_siblings_list
${PERF:-/usr/lib/linux-tools/6.8.0-155-generic/perf} --version
