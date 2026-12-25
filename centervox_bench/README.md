# CenterVox on Panda point clouds

Start with [Batch::filter](variants.hh#L114). This benchmark compares a reusable AVX2 filter with
[VAMP's vector overload](https://github.com/maVovk/motion-planning-benchmarks/blob/c71bf2bf2b524c7b16d235cc6a016fdf60cfb0f4/vcc-reproduction/vamp-vcc/src/impl/vamp/collision/filter_centervox.hh#L242).
The benchmark and optional Python binding opt into the new filter. VAMP, the planner and MVT stay unchanged.

## Where the speedup comes from

[Worker::run](filters.hh#L81) selects the four paths below. Times are in microseconds for 700 changing
Panda scenes with 31 mm voxels and a 1.19 m culling radius on a Ryzen 5 3600.

| Path | Filter | MVT build | Combined |
|---|---:|---:|---:|
| H0 · upstream vector overload | 2324.85 | 74.74 | 2400.68 |
| HF · iterate points directly with fresh pools | 964.26 | 74.82 | 1039.73 |
| H1 · also reuse the hierarchy pools | 923.02 | 73.46 | 996.84 |
| V · reusable flat grid and AVX2 | 433.49 | 76.00 | 510.31 |

**Filtering improved 5.36× and filtering plus MVT improved 4.70×** from H0 to V.
V won both comparisons in all 700 scenes. Direct iteration avoids rebuilding a point from three
wrapper calls (2.41×). Pool reuse added 1.04×. Switching from H1 to V added 2.13×.

- [Flat storage](flat.hh) gives each voxel a distance and an output index. At 31 mm the grid takes
  3.65 MB per worker. Only cells touched during this call need resetting.
- [The AVX2 loop](variants.hh#L144) culls eight points at once and computes voxel keys and distances
  to voxel centers. It commits winners in input order. A strict distance comparison keeps the first
  point on ties. The scalar tail handles fewer than eight remaining points.
- [The benchmark](measure.cpp#L106) compares every output byte and point order with H0 outside the
  timers. Each column averages per-scene medians over four shuffled passes (seeds 42–45) after
  warmup. Loading, output destruction, planning and queries are excluded.

## Reproduce the native comparison

Run from the repository root on Linux with AVX2, Clang, Eigen3, NumPy and PyYAML with LibYAML.
The setup script extracts the pinned VAMP sources and Panda inputs from this repository's
`vcc` history. Shallow clones need access to `origin`.

```bash
cd centervox_bench
bash setup.sh
OPENBLAS_NUM_THREADS=1 python3 prepare.py ../vcc-reproduction/vamp-vcc
bash pipeline.sh
python3 summarize.py --pipeline
grep ',all,H0/V,' ratios.csv
```

Read the `pipeline` row for filtering and `pipeline-total_us` for the combined time.
For the scalar and sparse controls, sanitizer checks and profiles run `bash reproduce.sh`
with `PERF` set to a working Linux perf executable. All outputs stay local.

## Optional Python binding

[regular.py](python/regular.py) converts samples to contiguous float32 once.
[extension.cpp](python/extension.cpp) copies them into a native vector, runs Batch and passes
the winners directly to MVT. A NumPy view owns the returned buffer through a capsule.
The Python call includes sampling and conversion, so its measured speedup was **2.45×**
(37.20 to 15.16 ms). Returning both clouds as lists took 26.40 ms in a separate pass.
In-place compaction took 15.07 ms and retained up to 2.52 MB instead of 274 KB.
All 6,300 paired calls matched stock point hashes and counts over three passes.

After native setup, run from the repository root with Python 3.12, GCC 13, AVX2/FMA and Eigen3.
The extension uses the build directory created by installing VAMP.

```bash
cd vcc-reproduction
python3.12 -m venv .venv
.venv/bin/python -m pip install ./vamp-vcc fire tqdm pyyaml
.venv/bin/python vamp-vcc/resources/problem_tar_to_pkl_json.py --robot panda
cd ../centervox_bench/python
bash reproduce.sh --timings
```

For sanitizer checks and profiles use `bash reproduce.sh` in the Python directory.
To generate flamegraphs, set `FLAMEGRAPH` to Brendan Gregg's FlameGraph checkout and run
`bash record.sh && bash render.sh`. Both profiling workflows require perf.
