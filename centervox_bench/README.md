# CenterVox on x86-64

[Python end-to-end results](python/README.md) include sampling and conversions. The regular fused binding reduced wall time from 37.20 to 15.16 ms (2.45×).

**Use the reusable AVX2 grid for 31 mm Panda clouds.** Across 700 changing scenes, native filtering plus unchanged MVT construction dropped from **2,401 to 510 µs** (4.70×, 700 wins). Against a reusable hierarchy it was 1.95× faster. MVT construction alone stayed near 75 µs. Python conversion, planning and queries were outside the test.

| Native pipeline | Filter µs | MVT µs | Total µs | Total p95 µs |
|---|---:|---:|---:|---:|
| H0 upstream vector overload | 2325 | 75 | 2401 | 4535 |
| HF fresh pools, direct iteration | 964 | 75 | 1040 | 1931 |
| H1 reused pools, direct iteration | 923 | 73 | 997 | 1856 |
| V AVX2 flat grid | 433 | 76 | 510 | 983 |

Times are means of per-scene medians, computed separately for each column. The largest hierarchy gain came from skipping the point-copying wrapper (2.41×). Reusing pools alone added only 1.04×, within pass variation. In the separate four-way control, H0/H1 was 2.35×, F0/F1 1.12×, H0/F0 2.86× and **H1/F1 1.36×** (700 wins).

| Filter only | Warm µs | Changing µs | Cycles/point | Instructions/point |
|---|---:|---:|---:|---:|
| H0 | 2331 | 2323 | 87.5 | 86.6 |
| H1 | 923 | 989 | 34.9 | 72.3 |
| F0 fresh flat | 816 | 811 | 29.6 | 42.4 |
| F1 reused flat | 726 | 727 | 27.9 | 40.6 |
| D dense index, upstream voxels | 791 | 796 | 29.7 | 59.9 |
| G generation stamps | 810 | 837 | 30.9 | 67.9 |
| V | 398 | 416 | 15.8 | 19.3 |

**Where cycles went.** Insertion took 94.5% of H0 and 98.5% of H1 samples. Replacing table traversal with D sped up H1 by 1.21× in a paired rerun. Grid initialization took 8.2% of F0 samples. AVX2 batched culling, keys and distances while preserving serial winner order. Against F1 it cut instructions 52%, branch misses 29% and cycles 44% per point. All nine profiles had zero lost samples.

F1 and V use 3,652,264 grid bytes plus up to 65,536 touched and 273,912 output bytes per worker. G used 5,478,396 grid bytes. Sparse blocks (B) lost to F1 at 31/20/10 mm on 28 scenes (1009/1168/1676 vs 720/896/1221 µs), but used 23.8 MB of blocks at 10 mm versus 109.2 MB dense.

## Reproduce

Run `bash reproduce.sh` here on Linux with Clang, Eigen3, Python, NumPy and PyYAML. Set `PERF` to a working perf executable if needed. The scripts regenerate inputs and overwrite results. The vendored filter matches blob `44dbc1d27778daf527052ab4e778e3f39e63cf0e`. No separate upstream commit was available. PyYAML replaced Ruby YAML. All input and output counts matched the bundled ARM CSV.

- Ryzen 5 3600, WSL2, CPU 0, Clang 20.1.8, C++17, `-O3 -march=native -ffp-contract=off -fno-fast-math`. See [environment](environment.txt).
- 82M input points, 3,270,988 representatives. Zero overflows or byte/order differences. Edge, reset, forced wrap, scalar fallback and ASan/UBSan checks passed. Leak detection disabled under ptrace.
- One warmup then eight rotated calls per scene, or four shuffled passes (seeds 42–45). Pass −1 records warmup including first grid allocation. H1 construction is outside timing. Reset and extraction are timed. Input loading, validation and output destruction are excluded. Controls and follow-ups ran separately with F1 repeated. The bundled initial run averaged 2352/2339/850/733 µs for upstream/lazy/fresh/reused.
- [Timings and logs](timings.tar.gz) · [category statistics and pass spread](summary.csv) · [paired wins](ratios.csv) · [counters](counters.csv) · [perf recordings, reports and binaries](perf.tar.gz). Each perf run covered three shuffled passes after preload and warmup, including checksum and output destruction. Extract with `tar xzf perf.tar.gz` in a separate directory and run `perf report --stdio -i profiles/V.data` or read `profiles/V.txt`.
