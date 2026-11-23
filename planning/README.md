# Часть 2: сравнение VAMP RRTConnect и OMPL RRTConnect + Coal

## Сборка

```sh
sudo apt-get update
sudo apt-get install -y build-essential cmake git ninja-build python3-venv pkg-config

python3 -m venv .venv
.venv/bin/python -m pip install --upgrade pip
.venv/bin/python -m pip install -r requirements-lock.txt
PREFIX=$(.venv/bin/python -c 'import sysconfig; print(sysconfig.get_paths()["purelib"] + "/cmeel.prefix")')

cmake -S . -B build-clang -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_C_COMPILER=/usr/bin/clang \
  -DCMAKE_CXX_COMPILER=/usr/bin/clang++ \
  -DCMAKE_PREFIX_PATH="$PREFIX" \
  -DMPB_BUILD_BENCHMARKS=ON -DMPB_BUILD_PLANNING=ON
cmake --build build-clang --parallel 8
```

### Бенчмарки и проверка путей

```sh
mkdir -p results/planning

./build-clang/planning_benchmark --benchmark_filter='^Planning(Scaling)?/' \
  --benchmark_min_time=1x --benchmark_repetitions=11 \
  --benchmark_out=results/planning/benchmark.json --benchmark_out_format=json

for planner in vamp ompl; do
  for count in 1 10 100; do
    ./build-clang/planning_benchmark --correctness "$planner" "$count" 42 101
  done
  for count in 100 1000 2000 3000 10000 100000; do
    ./build-clang/planning_benchmark --correctness "$planner" "$count" 42 101 --scene scaling
  done
done
```

### Экспорт траекторий

```sh
viewer_dir=$(mktemp -d)
mkdir -p "$viewer_dir/trajectories"
for planner in vamp ompl; do
  ./build-clang/planning_benchmark --correctness "$planner" 100 42 101 --scene scaling \
    --export "$viewer_dir/trajectories/$planner.json"
done
python3 planning/scripts/build_planning_viewer.py --results "$viewer_dir"
```

### Запись профилей

```bash
set -euo pipefail
perf_bin=perf
profile_dir=$(mktemp -d)
while read -r scene planner count repeats; do
  scene_args=()
  benchmark=Planning
  if [[ $scene == scaling ]]; then
    scene_args=(--scene scaling)
    benchmark=PlanningScaling
  fi
  stem="${planner}_${scene}_${count}"
  "$perf_bin" record -e cpu-clock:u -F 499 -m 1024 --call-graph dwarf,32768 \
    -o "$profile_dir/$stem.data" -- ./build-clang/planning_benchmark "$planner" "$count" \
    42 101 "${scene_args[@]}" --profile "$repeats"
  DEBUGINFOD_URLS= "$perf_bin" script -i "$profile_dir/$stem.data" -F comm,pid,tid,time,event,ip,sym,dso \
    | ~/FlameGraph/stackcollapse-perf.pl \
    | ~/FlameGraph/flamegraph.pl --title "$planner | $benchmark | $count spheres" \
    > "$profile_dir/$stem.svg"
  cp "$profile_dir/$stem.svg" "results/planning/$stem.svg"
done <<'CASES'
standard vamp 100 250
standard ompl 100 8
scaling vamp 100 4000
scaling ompl 100 420
scaling vamp 1000 500
scaling ompl 1000 300
scaling vamp 10000 120
scaling ompl 10000 180
CASES
```

## Нагрузки

- **`Planning`**. `generateProblem` размещает 1, 10 или 100 сфер по всей области сцены. Генератор гарантирует допустимость самих конфигураций, но существование пути между ними зависит от сцены.
- **`PlanningScaling`**. Берёт старт, цель и 10 препятствий из `Planning/10`, затем добавляет сферы в боковую полосу. Прямой путь перекрывается 10 сферами, расположенными вне "стены".

### Скриншоты нагрузок

![image](../results/planning/planning.png)


![image](../results/planning/planning_scaling.png)

VAMP и OMPL в обеих сценах со 100 сферами. Красная линия показывает путь кончика захвата.

## Методика измерений

Измерения выполнены на AMD Ryzen 5 3600 под Linux/WSL2
в сборке `Release` с Clang 20.1.8 и флагами
`-O3 -DNDEBUG -march=native -mavx2 -mfma`.

- **Поиск** — измеренное время вызова планировщика, записанное в `real_time`.
- **Подготовка** — `setup_us`, включая подготовку окружения и настройку планировщика для этого запроса.
- **Подготовка + поиск** — медиана суммы двух значений по каждому повтору.

Генерация сцены, проверка возвращённого пути и экспорт не учитываются.

Все комбинации прошли проверку с флагом `--correctness`, запускающим полный перебор препятствий.

## Результаты

Время приведено в миллисекундах. Сначала указано значение VAMP, затем OMPL + Coal.

### Обычная рабочая зона

| Сфер | Поиск, мс | Подготовка, мс | Подготовка + поиск, мс |
| ---: | ---: | ---: | ---: |
| 1 | 0,072 / 0,565 | 0,003 / 0,103 | 0,076 / 0,669 |
| 10 | 0,108 / 1,654 | 0,004 / 0,107 | 0,114 / 1,764 |
| 100 | 6,242 / 470,321 | 0,012 / 0,124 | 6,252 / 470,437 |

VAMP быстрее на всех трёх точках. При 100 сферах разница примерно в 75,4 раза.

### Боковая область

| Сфер | Поиск, мс | Подготовка, мс | Подготовка + поиск, мс |
| ---: | ---: | ---: | ---: |
| 100 | 0,347 / 2,366 | 0,010 / 0,113 | 0,356 / 2,490 |
| 1 000 | 3,475 / 3,825 | 0,169 / 0,383 | 3,572 / 4,176 |
| 2 000 | 2,491 / 4,249 | 0,183 / 0,837 | 2,766 / 5,086 |
| 3 000 | 3,754 / 4,412 | 0,270 / 1,324 | 4,024 / 6,110 |
| 10 000 | 12,903 / 5,143 | 1,751 / 4,031 | 15,014 / 9,507 |
| 100 000 | 436,731 / 10,345 | 12,569 / 54,330 | 464,651 / 64,994 |

Преимущество OMPL + Coal впервые наблюдается на точке с 10 000 сфер. Поиск быстрее в 2,5 раза, сумма подготовки и поиска — в 1,6 раза.

### Графики производительности

![Медианы времени поиска и подготовки по числу сфер в Planning для VAMP и OMPL + Coal](../results/planning/planning_performance.png)

![Медианы времени поиска и подготовки по числу сфер в PlanningScaling для VAMP и OMPL + Coal](../results/planning/planning_scaling_performance.png)


### Выводы

При генерации сфер в боковой области OMPL отбрасывает лишние объекты целыми блоками. При случайной генерации такого эффективного поиска не происходит, нам приходится много раз спускаться по дереву.

VAMP в свою очередь использует в качестве метрики расстояние от центра сцены, первого сустава робота. Эта эвристика не позволяет отбросить множество сфер сбоку от руки, поэтому время выполнения значительно растёт.


## Профили CPU

Flamegraphs записаны на той же сборке с seed `42/101`. Режим `--profile N` генерирует сцену один раз, затем повторяет подготовку и поиск.

| Сцена | Сфер | VAMP | OMPL + Coal |
| --- | ---: | --- | --- |
| `Planning` | 100 | [VAMP](../results/planning/vamp_standard_100.svg) | [OMPL](../results/planning/ompl_standard_100.svg) |
| `PlanningScaling` | 100 | [VAMP](../results/planning/vamp_scaling_100.svg) | [OMPL](../results/planning/ompl_scaling_100.svg) |
| `PlanningScaling` | 1 000 | [VAMP](../results/planning/vamp_scaling_1000.svg) | [OMPL](../results/planning/ompl_scaling_1000.svg) |
| `PlanningScaling` | 10 000 | [VAMP](../results/planning/vamp_scaling_10000.svg) | [OMPL](../results/planning/ompl_scaling_10000.svg) |
