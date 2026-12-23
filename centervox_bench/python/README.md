# Python CenterVox → MVT

**Use the regular NumPy path.** It won all 700 paired scenes. In-place compaction saved another 0.099 ms (0.65%, 428 wins, paired scene bootstrap 95% interval 0.040–0.155 ms). It retains a larger allocation and leaves p95 essentially unchanged.

| Method | Mean ms | p50 ms | p95 ms |
|---|---:|---:|---:|
| Installed Python pipeline | 37.20 | 35.07 | 70.89 |
| Regular fused binding | 15.16 | 14.37 | 28.41 |
| Optional in-place | 15.07 | 14.22 | 28.41 |
| Regular returning lists, one pass | 26.40 | 23.41 | 52.30 |

The stock stage run averaged 14.89 ms sampling, 10.26 ms creating lists, 14.04 ms in filter setup and binding (1.00 ms native) and 0.52 ms creating the environment and adding MVT (0.086 ms native). Passing the vector directly to MVT eliminates the filtered list round trip. Avoiding raw Python lists accounts for much more of the gain. In whole-process perf profiles, list traversal and destruction took 8.76% of stock cycles. NumPy random generation and index preparation took 33.64% of regular cycles. Optimize sampling next.

All 6,300 paired calls matched stock float32 point hashes and counts. All methods agreed on 2,100 robot validity checks per pass. Sanitizer and buffer lifetime tests passed.

The timed call starts with an in-memory Panda problem and ends when Python receives the VAMP environment, both point clouds and native timers. It includes upstream sampling, conversion, filtering, MVT construction and wrapping the outputs. Loading problems, correctness checks, destroying returned objects and running the planner are outside the timer.

## What changed

- [Regular](regular.py) keeps the original float64 samples, converts once to contiguous float32 and passes them to [one binding](extension.cpp). The binding copies XYZ into its native vector, filters with a reusable AVX2 grid, passes the resulting vector straight to the original MVT constructor, then exposes the representatives as a NumPy view with a capsule owner. No intermediate Python point lists. Use `lists(problem)` if both outputs must be lists.
- [Optional compaction](experiment.py) writes representatives into the front of the binding's own input vector, then shrinks its size. The original Python samples remain intact. Each winner's destination is at or before the current input position. Serial lane order keeps unread samples intact. Retaining the filtered view pins the full input allocation (up to 2.52 MB versus 274 KB for regular).
- The extension targets Panda only (31 mm cells, 1.19 m cull radius, 80 mm maximum query radius and 2.5 mm point radius). It uses the installed binding's fused multiply-add rounding without reassociating center subtraction. Using the earlier strict native flags changed winners in 24 of 700 scenes compared with the installed Python build.

## Reproduce

From this directory run `bash reproduce.sh`. Requires the VAMP build and Python 3.12 environment under `vcc-reproduction`, GCC 13, AVX2/FMA, Eigen3, Clang for sanitizer tests, and Linux perf (override with `PERF`). For just the regular version run `bash build.sh && bash run.sh regular.py`. The latter imports the VAMP installation from the reproduction environment and uses the system libstdc++.

Ryzen 5 3600, WSL2, CPU 0, one BLAS thread, NumPy 2.5.5, seed 0, 10,000 samples per primitive. One warmup per method, 700 scenes per shuffled pass (seeds 42–44), rotated call order. Statistics use each scene's median over three passes. List compatibility and the instrumented stock stage breakdown use separate single passes. Native filter timers have different boundaries. Stock excludes list conversion and the new timer includes the native XYZ copy. Compare wall times.

[Summary](summary.csv) · [Raw CSVs](measurements.tar.gz) · [Perf data and reports](perf.tar.gz). Separate whole-process cycle profiles include startup and teardown, with 70 scenes twice per method. The paired wall timings run without perf.

## Call stacks behind the speedup

[Shared-scale comparison](flamegraphs/comparison.svg) · [Stock](flamegraphs/stock.svg) · [Regular](flamegraphs/regular.svg) · [In-place](flamegraphs/compact.svg) · [Returning lists](flamegraphs/lists.svg)

Fixed-period user-cycle samples inside 140 calls per variant (70 scenes twice). Absolute counts are comparable across columns. Individual SVGs scale to their own totals.

| Phase | Stock | Regular | In-place | Regular returning lists |
|---|---:|---:|---:|---:|
| Sampling | 4,128 | 4,086 | 4,067 | 4,160 |
| Raw input to lists | 3,026 | — | — | — |
| Filter binding including conversions | 3,689 | — | — | — |
| Add MVT including conversions | 129 | — | — | — |
| Environment and float32 conversion | — | 25 | 33 | 33 |
| Fused binding | — | 210 | 192 | 210 |
| Return both clouds as lists | — | — | — | 4,011 |
| Total | 10,972 | 4,321 | 4,292 | 8,414 |

Stock spent 61% of sampled cycles creating lists and calling the filter binding. Sampling stayed almost unchanged. Returning lists again added 4,011 samples, supporting the conversion explanation. The stripped stock extension hides internal symbols, so these graphs cannot separate all binding costs from kernel execution or resolve the small in-place difference reliably. Use the unprofiled paired timings for speedups.

Run `bash record.sh && bash render.sh` after building. Requires Brendan Gregg's FlameGraph scripts in `$HOME/FlameGraph` or `$FLAMEGRAPH`. The profiler uses DWARF stacks and one sample per 2,000,003 user cycles. The method and phase labels are annotations from Python monotonic timestamps matched to perf timestamps. The remaining frames are native stacks. The profiling harness mirrors the calls to expose phase boundaries. It excludes startup, output checks and returned-object cleanup. All four sets of filtered hashes matched. Folded stacks and phase timestamps are checked in. Raw stack dumps stay local under `flamegraphs/*.data`.
