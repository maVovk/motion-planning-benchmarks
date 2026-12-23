set -eu
tar czf timings.tar.gz initial.csv control-*.csv extra-*.csv paired.csv pipeline.csv sweep-*.csv check.csv *.log
tar czf perf.tar.gz profiles/*.{stat,txt,data,sum} measure pipeline
