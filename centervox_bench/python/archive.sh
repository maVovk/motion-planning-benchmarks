set -eu
tar czf measurements.tar.gz baseline.csv regular.csv stages.csv paired.csv lists.csv
tar czf perf.tar.gz profiles/*.{count,data,txt} cv_ext.so
