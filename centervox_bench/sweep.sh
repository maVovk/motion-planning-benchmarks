set -eu
for mm in 31 20 10; do
  taskset -c 0 ./measure change "$mm" F1,B all/*scene00{01,26,51,76}.bin > sweep-$mm.csv 2> sweep-$mm.log
done
