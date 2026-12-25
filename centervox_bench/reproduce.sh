set -eu
bash setup.sh
bash environment.sh >environment.txt
bash initial.sh
bash build.sh
bash run.sh control H0,H1,F0,F1
bash run.sh extra F1,D,G,V
bash sweep.sh
taskset -c 0 ./measure change 31 H1,D,F1,V all/*.bin > paired.csv 2>paired.log
test ! -s paired.log
bash pipeline.sh
bash check.sh 2>check.log
bash profile.sh >perf.log 2>&1
python3 summarize.py
bash archive.sh
