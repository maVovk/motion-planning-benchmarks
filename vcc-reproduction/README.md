# VCC and CAPT benchmark reference

Run the commands below from `vcc-reproduction/`. The local `.venv` already contains the patched VAMP extension.

## Check collision correctness

```bash
.venv/bin/python check_diversity.py
.venv/bin/python check_diversity.py --full
```

[The checker](check_diversity.py) rebuilds CAPT and VCC’s Multilevel Voxel Table (MVT) from identical CenterVox points on each bundled frame. It checks selected configurations against direct sphere-to-point distances and replays two known failures on SCDF-filtered clouds. The quick run includes the previously failing configurations. The full run compares both indexes on every self-collision-free configuration among the first 1,024 Halton samples per robot.

A successful run prints the check count and mean number of occupied cells gained or lost per step for each sequence. Run without Python’s `-O` flag so assertions stay enabled.

### Local CAPT fix

[The tree builder](vamp-vcc/src/impl/vamp/collision/capt.hh) now scans the lower partition from the split outward and includes the point radius when pruning candidates. On the original three resampling sequences, disagreements fell from **71 to 0 across 48,363 configuration-frame checks**. Both SCDF examples also passed.

After editing C++ code, rebuild from the local checkout and rerun the checks.

```bash
.venv/bin/python -m pip install --force-reinstall --no-deps ./vamp-vcc
.venv/bin/python check_diversity.py
```

## Use the partial-change workload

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

### Generate another workload

[The generator](generate_diversity_workload.py) requires a new output directory. Omit the optional arguments to reproduce the bundled defaults. The checker always reads the bundled default dataset.

```bash
.venv/bin/python generate_diversity_workload.py --output /tmp/vcc-default
.venv/bin/python generate_diversity_workload.py --output /tmp/vcc-small \
  --base fetch:cage:1 --percentages 0 1 5 10 50 100 --seed 42
```

## Find or rerun the static benchmark

**[Saved results](results/) and [paper comparison](REPORT.md) predate the CAPT fix.** The [runner](run.sh) reuses nonempty per-method CSVs. Running `bash run.sh` with those files present will reuse old measurements. [summarize.py](summarize.py) regenerates summary tables from the CSVs.

To time a fresh pair without overwriting the archived results, use a new directory and the same available logical CPU for both methods. This example uses CPU 0.

```bash
out=$(mktemp -d)
echo "$out"
for method in capt mvt; do
  taskset -c 0 .venv/bin/python benchmark.py ur5 "$method" "$out/ur5-$method.csv"
done
```

[benchmark.py](benchmark.py) measures static planning pipelines using SCDF for CAPT and CenterVox for MVT. It does not consume the partial-change files. Incremental update timing is still pending.

## Run the native C++ benchmark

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
