# VCC и CAPT

## Проверка столкновений с изменяемым облаком точек

### Что сравниваем

Между кадрами часть точек удаляется и часть добавляется. После обновления каждый метод проверяет, пересекается ли заданная сфера хотя бы с одной точкой облака с учётом радиуса точки. Методы различаются устройством индекса, способом его обновления и тем, где они ищут точки для проверки.

| Обозначение | Как работает |
| --- | --- |
| **CAPT rebuild** — CAPT с пересборкой | Дерево делит пространство на области и заранее хранит для каждой области список точек, которые могут столкнуться со сферой с центром в этой области. В список могут попасть точки из соседних областей. При запросе дерево по центру сферы находит один список и проверяет расстояния до его точек. В этом варианте после каждого пакета изменений CAPT целиком строится заново по новому облаку. |
| **MVT rebuild** — MVT с пересборкой | Многоуровневая таблица вокселей хранит точки в ячейках регулярной трёхмерной сетки. Для запроса выбираются ячейки, которые может пересечь сфера, затем проверяются их точки. После каждого пакета изменений таблица целиком строится заново по новому облаку. |
| **A · mutable k-d tree** — изменяемое k-d-дерево | Дерево делит пространство плоскостями вдоль координатных осей и хранит точки блоками в листьях, то есть в конечных узлах. Пакет удалений и вставок обновляет существующее дерево. Перестройка выполняется для поддеревьев, которым она требуется. При запросе обход продолжается по ветвям, чьи ограничивающие параллелепипеды пересекаются со сферой с учётом радиуса точки. |
| **B · lazy-16** — списки по мере запросов | Использует то же дерево и обновление, что A. Пока у области центра сферы нет действующего списка кандидатов, запрос выполняет обычный обход A. После 16 таких запросов к одной области в текущем кадре строится список для следующих запросов. |
| **B · eager** — списки заранее | Использует то же дерево и обновление, что A. Списки кандидатов строятся для всех листьев при создании индекса. После пакета изменений затронутые списки восстанавливаются до первого запроса. |

Как и в CAPT, в списки B попадают точки из соседних областей, если сфера с центром в данной области может их пересечь. При обновлении список сбрасывается, если изменилась сама область или достаточно близкая к ней точка. Списки, которые остались актуальными, используются в следующих кадрах. Поэтому A и B позволяют отдельно проверить, окупается ли подготовка списков при одном и том же устройстве дерева.

### От 0 до 100% изменений после фильтрации

![Медианное время кадра в зависимости от доли изменённых точек для UR5, Panda и Fetch с 95%-ми доверительными интервалами](results/frame-runtime.png)

### От 0 до 20% изменений, линейная шкала времени

![Время кадра при небольших изменениях для MVT, изменяемого k-d-дерева и lazy-16](results/frame-runtime-linear.png)

На первом графике показаны все пять методов с общей логарифмической шкалой времени. На втором подробнее показаны MVT, A и lazy-16 при небольших изменениях, включая дополнительные промежуточные уровни. У каждой панели второго графика своя шкала времени.

По оси X отложена доля изменений после CenterVox, вычисленная как `100 × (число удалённых точек + число добавленных точек) / (число точек до обновления + число точек после обновления)`. По оси Y — время обновления или пересборки индекса и выполнения 4 096 запросов на пересечение со сферой, в миллисекундах.

Линии показывают медианы по 15 парным повторам после трёх прогревочных запусков. При высокой вариативности число повторов увеличивали до 30. Полосы показывают 95%-е доверительные интервалы для медианы в каждой точке. Интервалы рассчитаны по 2 000 бутстрэп-выборкам для каждого условия. [Время и доверительные интервалы для всех измеренных объёмов запросов](results/frame_runtime_ci.csv)

### Что показали замеры

| Условие | Парное ускорение по времени кадра | 95%-й доверительный интервал |
| --- | ---: | ---: |
| UR5, сдвиг слоёв, 1,28% изменений после фильтрации, 256 запросов | A быстрее пересборки MVT в **1,87 раза** | 1,83–2,02× |
| UR5, сдвиг слоёв, 26,13% изменений после фильтрации, 4 096 запросов | Пересборка MVT быстрее A в **4,45 раза** | 4,30–4,68× |
| Panda, пересэмплирование, 63,50% изменений после фильтрации, 4 096 запросов вблизи изменений | Скорость lazy-16 относительно A составила **0,73×** | 0,72–0,75× |

В опыте с Panda запросы вблизи изменений использовали готовые списки 2 380 раз за пакет. При этом пришлось построить 63 списка, а общее время lazy-16 оказалось больше, чем у A. В контрольном опыте с UR5 оба варианта сдвига удаляли и добавляли по 149 точек. При сдвиге компактной группы изменились 14 листьев k-d-дерева, при выборе точек случайным образом — 90. Медианное время обновления составило соответственно 51,0 и 94,7 мкс.

<details>
<summary>Дополнительные результаты и проверки локального прогона</summary>

- В серии из 1 000 переходов UR5 со сдвигом слоёв при 4 096 запросах p99 времени кадра составил 113 мкс у MVT, 317 мкс у A и 446 мкс у lazy-16. Парное ускорение MVT относительно A по целым циклам составило 1,99× (1,93–2,03×). Интервал относится к повторению одной и той же последовательности.
- На переходе Panda с пересэмплированием при 63,50% изменений и 4 096 запросах lazy-16 дал 153 попадания в готовые списки при удалённых запросах и 2 380 при близких. Скорость относительно A составила соответственно 0,889× (0,847–0,908×) и 0,735× (0,718–0,752×). Число построенных списков выросло с 8 до 63. При 65 536 запросах на том же переходе скорость lazy-16 составила 0,722× от A (0,712–0,731×). Под списки было зарезервировано 259 080 байт у lazy-16 и 926 384 байта у eager.
- В опыте с UR5 при одинаковом числе правок компактный сдвиг затронул 47 вокселей MVT, а случайный — 153. Первый переход UR5 со сдвигом слоёв перемещает 6 000 исходных строк, при этом пакет изменений после CenterVox пуст. К шестому кадру изменилось 30% исходных строк, при этом хеш отфильтрованного кадра совпал с исходным. У пересэмплирования на первом переходе меняется 7,99% отфильтрованных точек в 219 вокселях, каждый из которых сохраняет занятость.
- При обучении адаптивной политики для сравнения выбрали фиксированное значение K=64. На Fetch скорость адаптивной политики относительно lazy-64 по циклам составила 0,958× (0,924–0,981×) при пересэмплировании и 0,954× (0,945–0,968×) при сдвиге слоёв.
- Сборки Release и ASan/UBSan проверили по 126 кадров, 7 201 320 запросов на пересечение со сферой и 96 726 групп конфигураций. Пропущенных и лишних столкновений не было. ASan/UBSan запускались с `ASAN_OPTIONS=detect_leaks=0` из-за ограничения песочницы на LeakSanitizer. Независимая Python-проверка подтвердила точное совпадение всех массивов CenterVox и индексов и границ групп Halton. Максимальное расхождение координат прямой кинематики составило около 0,51 мкм.
- Быстрая и полная проверки исходных CAPT и MVT прошли с установленным расширением и с отдельной сборкой GCC с включёнными C++-проверками `assert`. Исходный VCC1 решил три контрольные задачи с обоими индексами. Просмотрщик проверен на шести последовательностях в Linux, включая слои изменений, синхронизацию камер, воспроизведение и экспорт PNG.

Прогон E0–E4 дал 115 040 строк замеров. После завершения замеров оставшиеся этапы были запущены отдельно, поскольку запущенный скрипт был изменён во время работы. Отдельный быстрый прогон скрипта прошёл целиком. Подробные локальные артефакты лежат в `native/results.mutable-local/validated/`. В `timing/` находятся таблицы `results.csv`, `summary.csv`, `rebuild_wins.csv`, `leader_changes.csv`, `sequence_summary.csv` и графики времени, памяти и повторного использования списков. В `data/` находятся статистика нагрузок и манифест экспорта, в `pilot/` — распределения E0, в `adaptive/` — калибровка и результаты адаптивной политики, в `rss/` — замеры памяти процессов. Команды и сведения о системе записаны в `commands.log` и `system.log`. Контрольные снимки просмотрщика лежат в `native/results.mutable-local/snapshots/`.

</details>

### Как воспроизвести

Запустите команды из каталога `vcc-reproduction/`. Замеры сделаны на Ryzen 5 3600 с привязкой к одному логическому процессору. Использовалась сборка Release на Clang 20.1.8 с SIMD по восемь значений float32.

```bash
CXX=clang++ native/run_mutable.sh native/results.mutable-report full
python3 -m pip install matplotlib
python3 visualization/plot_runtime.py \
  native/results.mutable-report/timing/frame_runtime_ci.csv native/results.mutable-report/timing
```

Доверительные интервалы рассчитывает утилита на C++, а скрипт Python читает готовую таблицу и строит графики. Замер начинается с уже подготовленного кадра CenterVox или пакета изменений и заканчивается после всех запросов.

<details>
<summary>Подробные команды, проверки и форматы данных</summary>

Run from `vcc-reproduction/` on Linux. The native experiment needs a C++17 compiler, CMake, Eigen3 and JsonCpp (`libjsoncpp-dev` on Debian or Ubuntu), plus the existing VAMP build dependencies. The VCC1 target and `native/run.sh` still use their original build and inputs.

```bash
CXX=clang++ native/run_mutable.sh native/results.mutable-smoke smoke
CXX=clang++ native/run_mutable.sh native/results.mutable-full full
```

The runner records the checkout SHA, the plan's reference SHA, the input paths, commands, build configuration, hardware and CPU affinity. Set `VAMP_DEPS` if more than one VAMP `_deps` directory is present. Use `VCC_MUTABLE_CPU`, `VCC_MUTABLE_JOBS` and `VCC_MUTABLE_BUILD` to select the pinned core, build parallelism and build directory. Use `VCC_MUTABLE_EXPERIMENT=E3` and optionally `VCC_MUTABLE_SELECTION=panda/sweep` to run a subset. The full profile runs the E0 pilot first. The smoke profile shortens the repetition counts, query packs and E2 stress run.

#### Отдельные этапы

```bash
cmake -S native -B native/build-mutable -DCMAKE_BUILD_TYPE=Release -DVCC_BUILD_MUTABLE=ON
cmake --build native/build-mutable --target mutable_cloud --parallel 2
ctest --test-dir native/build-mutable --output-on-failure

bin=native/build-mutable/mutable_cloud
out=native/results.mutable-manual
"$bin" export pointcloud-diversity/manifest.json native/mutable/config.json "$out/data" "$(git rev-parse HEAD)" --controls
"$bin" check "$out/data"
"$bin" run "$out/data" "$out/pilot" E0
"$bin" run "$out/data" "$out/timing" all
"$bin" aggregate "$out/timing"
"$bin" adaptive "$out/data" "$out/timing" "$out/adaptive"
"$bin" aggregate "$out/adaptive"
"$bin" rss "$out/data" "$out/rss/B-lazy-16" ur5/sweep B-lazy-16
```

Use one fresh process per RSS method with the same robot, mode, frames and queries. The runner includes five such executions. On Linux, run an individual timing command under `taskset -c CPU` with an allowed core.

The existing Python checker is an independent regression, including its legacy SCDF witness configurations.

```bash
.venv/bin/python check_diversity.py
.venv/bin/python check_diversity.py --full

cmake -S native -B native/build-mutable-asan -DCMAKE_CXX_COMPILER=clang++ \
  -DCMAKE_BUILD_TYPE=Debug -DVCC_BUILD_MUTABLE=ON \
  -DCMAKE_CXX_FLAGS="-O1 -gline-tables-only -fno-omit-frame-pointer -fsanitize=address,undefined"
cmake --build native/build-mutable-asan --target mutable_cloud --parallel 2
ctest --test-dir native/build-mutable-asan --output-on-failure
native/build-mutable-asan/mutable_cloud check "$out/data"
```

In a sandbox that prevents LeakSanitizer from attaching, use `ASAN_OPTIONS=detect_leaks=0` for the sanitizer commands. This leaves address and undefined-behavior checks active.

#### Входные данные и замеры

- `data/viewer_manifest.json` describes format version 1. It links the original NPYs, per-frame filtered `<f4` XYZ arrays, `<u8` IDs, D/I arrays, the workspace and robot radii. Float32 signed zeros are canonicalized. A coordinate and its duplicate rank have stable IDs within one sequence, allowing a reverse transition to restore the prior IDs exactly. Hashes use FNV-1a. Each trace stores float32 XYZR, Halton sample indices and configuration offsets. The first 1,024 Halton samples form the stock prefix. Extra samples support the extended and locality runs.
- `data/workload_stats.csv` records every stock 0→t and adjacent forward transition, raw and filtered change fractions, distinct touched MVT cells, occupancy changes, change-count histograms and collision flips on a fixed evenly spaced subset of 1,024 stock spheres. Generated workloads have distinct condition names. `--controls` exports fine levels, resample seeds, reverse sweep, equal-shift local and random edits, and a labelled rigid group with 100 steps. Fine-level replacement order is preserved in NPY. The analysis treats seed variants sharing endpoints as related observations.
- `timing/results.csv` records per-method timings for matched inputs. `repeat=-1` identifies the separate diagnostics pass. It carries topology, counters and memory when available. Timed rows carry answer hashes and phase timings. The query hashes identify both the preceding and the measured packet. Warmup rows are excluded. For independent full runs the runner uses 3 warmups and 15 paired repeats, increasing to 30 if any method's frame-time upper quartile exceeds 1.25 times its lower quartile. Q=0 leaves per-sphere time undefined. An eager run that hits its explicit limit is marked unavailable.
- `timing/list_events.csv` records the E0 list builds, invalidations, evictions and aborted builds. The event codes are 0, 1, 2 and 3. Step 0 covers the preceding packet and step 1 covers the measured transition. Aggregate hit and invalidation counters for the other experiments are in `results.csv`. E3 counts queries inside the old cells whose lists were actually invalidated. When near and far groups can be paired on both radius and collision status, the runner uses those pairs. The actual pack size, near count, collision count and mean radius appear in the results.
- Aggregation produces `summary.csv`, `frame_runtime_ci.csv` with pointwise median runtime intervals, `sequence_summary.csv`, `rebuild_wins.csv`, `leader_changes.csv` and SVGs. The E0 histogram table is `pilot_distribution.csv`. Speedups are paired to A, CAPT and MVT. The 95% bootstrap intervals use paired repeats for independent frames and whole cycles for the repeated sequence. The E2 totals include initial index construction once, and the forward segment is reported separately. An interval crossing 1 leaves the timing advantage uncertain.
- `adaptive/adaptive_profile.json` records paired A and eager cache-hit costs, build and drop costs, and the implied occupancy and candidate-count thresholds. It uses UR5 and Panda to choose the strongest fixed K by median E4 speedup and to calibrate the adaptive policy. The Fetch holdout evaluates both policies over independent transitions and the long replay. The adaptive policy uses past visits in each cell to estimate future reuse. Missing history falls back to K=16.
- Reserved memory tracks container capacity. The ID registry and LRU accounting estimate allocator-node overhead. The temporary rebuild field counts the largest point scratch buffer during the instrumented transition. RSS is a process-wide measurement with the same input loading for each comparison. CAPT's internal list storage includes SIMD padding.

CAPT and MVT are rebuilt with identical CenterVox input. A and each B policy share a tree and partition rules. The benchmark excludes FK, filtering, delta extraction, disk I/O, output and correctness checks from measured phases. The floating-point predicate uses float32 with contraction disabled. The native checker records float32 and double evidence on a mismatch. The query traces use the same validated Halton sample indices as Python. Sub-micrometre FK differences can occur because the installed Python extension uses different floating-point contraction settings.

The experiment compares methods for already prepared deltas and exact sphere queries. Conclusions about live sensor input, incremental filtering, mutable MVT and end-to-end planning need separate measurements. The plan makes mutable MVT optional. Streaming median is conditional on profiling showing a material split-selection cost.

</details>

### Просмотрщик облаков точек

Просмотрщик загружает шесть исходных NPY-файлов через отображение в память и работает до сборки эксперимента.

```bash
python3 -m pip install -r visualization/requirements.txt
python3 visualization/view_clouds.py --manifest pointcloud-diversity/manifest.json
python3 visualization/view_clouds.py --manifest pointcloud-diversity/manifest.json \
  --robot panda --mode sweep --frame 10 --compare previous --artifacts native/results.mutable-report/data
```

On Linux, use Python 3.10 or later with an Open3D wheel and a working graphical session with current Mesa or GPU drivers. Under WSL, use WSLg or a configured display. A Conda-provided C++ runtime can shadow the system one. If the import reports a missing GLIBCXX version, run from a system Python virtual environment with its system runtime. On macOS, use a native Python version and architecture supported by the Open3D wheel, and launch the viewer from the desktop session.

At startup the viewer compares sweep frame 10 with frame 0. Use the slider or left and right arrows to move between frames. Press Space to play or pause and set the speed in the sidebar. Drag to rotate, use the standard Open3D pan gesture to translate, and scroll to zoom. Reset, Top and Side select fixed views. The camera follows the scene across modes and frames. Side by side synchronizes both cameras.

The changes view uses gray for shared positions, orange for removals and blue for insertions. Sweep arrows follow raw row IDs. CenterVox and resample layers turn the arrows off. Display sampling is deterministic and the counts use the full arrays. The comparison can use frame zero, the previous frame or any selected reference. Frame 0 reports that no previous frame exists.

With `--artifacts`, use the CenterVox representation or the Raw and CenterVox view. Measured frame pairs load the native D/I arrays. Other pairs compare exported IDs. Voxel counts come from the C++ export and are marked unavailable for pairs outside the exported workload table. The `Save PNG and view` button writes a PNG and camera JSON under `visualization/snapshots/` by default. Choose another directory with `--snapshot-dir`.

```bash
python3 visualization/view_clouds.py --artifacts native/results.mutable-report/data --check
python3 visualization/view_clouds.py --robot panda --mode resample \
  --verify-view --capture-and-close --snapshot-dir visualization/snapshots
```

## Статический бенчмарк и исходные данные

Run the commands below from `vcc-reproduction/`. The local `.venv` already contains the patched VAMP extension.

### Check collision correctness

```bash
.venv/bin/python check_diversity.py
.venv/bin/python check_diversity.py --full
```

[The checker](check_diversity.py) rebuilds CAPT and VCC’s Multilevel Voxel Table (MVT) from identical CenterVox points on each bundled frame. It checks selected configurations against direct sphere-to-point distances and replays two known failures on SCDF-filtered clouds. The quick run includes the previously failing configurations. The full run compares both indexes on every self-collision-free configuration among the first 1,024 Halton samples per robot.

A successful run prints the check count and mean number of occupied cells gained or lost per step for each sequence. Run without Python’s `-O` flag so assertions stay enabled.

#### Local CAPT fix

[The tree builder](vamp-vcc/src/impl/vamp/collision/capt.hh) now scans the lower partition from the split outward and includes the point radius when pruning candidates. On the original three resampling sequences, disagreements fell from **71 to 0 across 48,363 configuration-frame checks**. Both SCDF examples also passed.

After editing C++ code, rebuild from the local checkout and rerun the checks.

```bash
.venv/bin/python -m pip install --force-reinstall --no-deps ./vamp-vcc
.venv/bin/python check_diversity.py
```

### Use the partial-change workload

[The manifest](pointcloud-diversity/manifest.json) lists six NumPy files. Each contains 21 frames of float32 XYZ coordinates in metres, shaped `(frames, points, 3)`. Row IDs stay fixed within each sequence.

| Scene | Points per frame | Resample¹ | Sweep¹ |
|---|---:|---:|---:|
| UR5 table_pick | 120,000 | 1.90 | 15.95 |
| Panda bookshelf_tall | 150,000 | 3.65 | 49.25 |
| Fetch cage | 80,000 | 0.00 | 2.00 |

¹ Mean number of MVT cells that gained or lost occupancy per consecutive step, estimated from CenterVox output and the MVT grid dimensions.

- **Resample** replaces scattered points with new samples from the same primitive.
- **Sweep** shifts successive spatial slabs sideways by 40 cm. It can split objects across slabs. An earlier inward sweep crashed CenterVox on UR5. The cause remains unresolved.

**Choose the frame pair carefully.** Compare frame 0 with frame 10 for 50% replacement. Compare frame 9 with frame 10 for a 5% step. The manifest records these counts as `changed_points` and `changed_since_previous`, respectively. They count raw rows before filtering.

```python
import numpy as np

frames = np.load("pointcloud-diversity/fetch-cage-1-sweep.npy", mmap_mode="r")
before, after = frames[9], frames[10]
rows = np.flatnonzero(np.any(before != after, axis=1))
removed, added = before[rows], after[rows]
print(len(rows))  # 4000
```

#### Generate another workload

[The generator](generate_diversity_workload.py) requires a new output directory. Omit the optional arguments to reproduce the bundled defaults. The checker always reads the bundled default dataset.

```bash
.venv/bin/python generate_diversity_workload.py --output /tmp/vcc-default
.venv/bin/python generate_diversity_workload.py --output /tmp/vcc-small \
  --base fetch:cage:1 --percentages 0 1 5 10 50 100 --seed 42
```

### Find or rerun the static benchmark

**[Saved results](results/) and [paper comparison](REPORT.md) predate the CAPT fix.** The [runner](run.sh) reuses nonempty per-method CSVs. Running `bash run.sh` with those files present will reuse old measurements. [summarize.py](summarize.py) regenerates summary tables from the CSVs.

To time a fresh pair without overwriting the archived results, use a new directory and the same available logical CPU for both methods. This example uses CPU 0.

```bash
out=$(mktemp -d)
echo "$out"
for method in capt mvt; do
  taskset -c 0 .venv/bin/python benchmark.py ur5 "$method" "$out/ur5-$method.csv"
done
```

[benchmark.py](benchmark.py) measures static planning pipelines using SCDF for CAPT and CenterVox for MVT. It does not consume the partial-change files.

### Run the native C++ benchmark

From this checkout, run all three robots and both methods with

```bash
bash native/run.sh
```

[The runner](native/run.sh) builds a Release executable, pins it to the first allowed CPU (or pass a CPU number), and writes six CSVs and summary tables to a fresh `native/results.*` directory. Allow about 1 GB of temporary space for one robot at a time. It uses CMake, GCC, Eigen3 and the dependencies already fetched under `vamp-vcc/build/*/_deps`. If multiple builds exist, configure CMake with `-DVAMP_DEPS=/absolute/path/to/_deps`.

[The exporter](native/export.py) uses the Python reference sampler and prepared `problems.pkl` datasets. It writes one binary input for both methods. [The C++ executable](native/benchmark.cpp) reads that input and runs filtering, index construction, RRT-Connect and simplification without a Python runtime. CSV columns and native timing boundaries match the reference. Input export, file reads and CSV writes are outside the stage timers.

For a quick comparison, use a fresh input file and run the executable directly.

```bash
cmake -S native -B native/build -DCMAKE_BUILD_TYPE=Release
cmake --build native/build
work=$(mktemp -d)
.venv/bin/python native/export.py ur5 "$work/ur5.bin" --limit 5
native/build/benchmark "$work/ur5.bin" capt "$work/capt.csv"
native/build/benchmark "$work/ur5.bin" mvt "$work/mvt.csv"
head "$work/"*.csv
```

Omit `--limit` to export all 700 problems. The binary format uses native float32 values and is intended for local reuse. Rebuild the executable after C++ header changes. For full runs, regenerate summaries with `.venv/bin/python summarize.py PATH_TO_RESULTS`. Both runners currently measure static reconstruction.
