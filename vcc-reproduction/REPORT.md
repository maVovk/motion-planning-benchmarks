# VCC paper reproduction

> The saved CSVs and timings below predate the local CAPT correction. The patched tree includes candidates from the near end of each sorted half and accounts for the point radius during pruning. Construction cost and planning decisions can change. The runner reuses existing CSVs.

## Partial point clouds and collision checks

Each scene in `pointcloud-diversity/` has two 21-frame sequences sharing the same initial cloud. The original resampling sequence replaces scattered points on unchanged surfaces. The synthetic sweep translates successive spatial slabs by 40 cm along a horizontal axis. This exercises gains and losses of occupied cells and can split objects across slabs. It does not simulate rigid object trajectories.

The manifest records both the number of rows replaced since frame zero and the number changed since the preceding frame. Each consecutive step changes 5% of rows. Compare each target to frame zero for a 0–100% replacement sweep.

After building and installing the patched VAMP extension in the local virtual environment, run these commands from `vcc-reproduction/`. Generation requires a new output directory.

```sh
.venv/bin/python generate_diversity_workload.py --output /tmp/new-clouds
.venv/bin/python check_diversity.py
.venv/bin/python check_diversity.py --full
```

The checks read the bundled default workload. They compare CAPT and MVT on identical CenterVox points, check selected configurations against direct sphere distances, and replay the two SCDF regressions. The full option expands the comparison to all self-collision-free configurations among the first 1,024 Halton samples per robot. Both modes rebuild the indexes independently per frame.

## Original measurements

The public VCC implementation ran on an AMD Ryzen 5 3600 under WSL2, built with GCC 13.3.0 and AVX2. All six timed runs were pinned to logical CPU 0. The paper used an Intel Core i7-12700 for desktop results and an Orange Pi 5B for its primary embedded results. Local absolute timings reflect the different CPU and software environment.

## Method

- VCC source revision `96a0d556e9677bb91c755aed7d268fa2772035b9` and parent checkout `dev` at `557a91c`.
- Seven MotionBenchMaker scenes with 100 instances each, for each of UR5, Panda and Fetch. One trial per valid instance for SCDF + CAPT and CenterVox + MVT.
- Used 10,000 points per primitive, SCDF radius 0.02 m, CenterVox voxel side length 0.031 m, and balanced dynamic-domain RRT-Connect with a one-million-iteration and one-million-sample cap. Reset the upstream Halton sampler per instance. The upstream point cloud generator seeds NumPy with 0 for each scene conversion.
- Recorded native nanosecond timings. Filtering and construction include every valid instance. The individual planning means use each method’s solved instances. The planning speedups and end-to-end comparisons use instances solved by both methods. End-to-end sums filtering, construction, planning and simplification. These stage timers exclude point generation, Python overhead and I/O.
- Speedup is CAPT mean divided by VCC mean. Table I and Table III means are rounded in the paper. Figure 7 groups by scene, so compare its 7.71× desktop and 4.23× Orange Pi end-to-end headlines with the local aggregation as reference points. The local scene breakdown includes mean and 95th percentile in `results/end-to-end-scenes.csv`.
- The published latency benchmark provides CAPT and VCC pipelines. The standalone recorded-query replay, NanoFLANN, dense-grid memory comparison and MPNet/NPU experiments were outside these runs.

Run `bash run.sh 0` from this directory. The runner reuses completed CSVs and regenerates comparison tables. The frozen Python dependencies are listed in `requirements-installed.txt`. Per-problem CSVs are in `results/`. The matching source repository and datasets are in `vamp-vcc/`.

[VCC paper](https://rasevents.org/uploads/documents/pdfviewer/b1/d6/223112-5124.pdf) · [Authors’ source](https://github.com/nycu-caslab/vamp-vcc/tree/96a0d556e9677bb91c755aed7d268fa2772035b9)

## Results

- VCC reduced mean construction latency by 72.6× to 391.4× across the three robots.
- Planning speedup was 0.91× on UR5, 0.82× on Panda and 2.29× on Fetch. The public pipelines use different point cloud filters, so these planning ratios also reflect any change in planner workload.
- End-to-end speedup ranged from 5.07× to 7.60× across robots.
- For the RRT-C portion of Table IV, local Fetch bookshelf-thin planning averaged 22.665 ms with CAPT and 13.623 ms with VCC across 87 paired solutions (1.66×). The paper reports 1.67 and 1.13 ms on Orange Pi 5B, and 1.56 and 1.10 ms on Raspberry Pi 5.

| Robot   | Method   | Stage   |   N |   Local mean (ms) |   Local SD (ms) |   Paper mean (ms) |   Paper SD (ms) |
|:--------|:---------|:--------|----:|------------------:|----------------:|------------------:|----------------:|
| ur5     | capt     | filter  | 689 |             9.565 |           3.507 |             8.990 |           3.250 |
| ur5     | capt     | build   | 689 |             7.531 |           3.924 |            11.040 |           4.470 |
| ur5     | capt     | plan    | 689 |             0.475 |           1.229 |             1.260 |           3.020 |
| ur5     | mvt      | filter  | 689 |             1.169 |           0.428 |             2.540 |           0.920 |
| ur5     | mvt      | build   | 689 |             0.104 |           0.040 |             0.140 |           0.040 |
| ur5     | mvt      | plan    | 689 |             0.521 |           1.316 |             0.960 |           2.130 |
| panda   | capt     | filter  | 699 |             9.297 |           3.662 |             8.280 |           3.560 |
| panda   | capt     | build   | 699 |             6.440 |           4.114 |             9.900 |           5.280 |
| panda   | capt     | plan    | 699 |             0.439 |           0.695 |             1.220 |           1.860 |
| panda   | mvt      | filter  | 699 |             1.081 |           0.437 |             2.360 |           0.850 |
| panda   | mvt      | build   | 699 |             0.089 |           0.039 |             0.120 |           0.050 |
| panda   | mvt      | plan    | 699 |             0.535 |           0.860 |             0.990 |           1.390 |
| fetch   | capt     | filter  | 679 |            10.450 |           3.959 |            10.610 |           4.230 |
| fetch   | capt     | build   | 679 |            47.697 |          32.726 |            79.280 |          39.320 |
| fetch   | capt     | plan    | 672 |            34.925 |          92.686 |            98.600 |         161.890 |
| fetch   | mvt      | filter  | 679 |             1.650 |           1.016 |             2.750 |           1.020 |
| fetch   | mvt      | build   | 679 |             0.122 |           0.206 |             0.150 |           0.060 |
| fetch   | mvt      | plan    | 669 |            15.183 |          34.109 |            29.890 |          64.730 |

| Robot   |   Local filter |   Local build |   Local plan |   Paper filter |   Paper build |   Paper plan |   CAPT end-to-end (ms) |   VCC end-to-end (ms) |   Local end-to-end |   Paired solved |
|:--------|---------------:|--------------:|-------------:|---------------:|--------------:|-------------:|-----------------------:|----------------------:|-------------------:|----------------:|
| ur5     |          8.186 |        72.623 |        0.911 |          3.539 |        78.857 |        1.312 |                 18.063 |                 2.375 |              7.605 |             689 |
| panda   |          8.598 |        72.573 |        0.820 |          3.508 |        82.500 |        1.232 |                 16.880 |                 2.525 |              6.686 |             699 |
| fetch   |          6.333 |       391.434 |        2.288 |          3.858 |       528.533 |        3.299 |                 96.396 |                19.007 |              5.072 |             669 |

| Robot   | Method   |   Solved |   Valid |   Total |
|:--------|:---------|---------:|--------:|--------:|
| ur5     | capt     |      689 |     689 |     700 |
| ur5     | mvt      |      689 |     689 |     700 |
| panda   | capt     |      699 |     699 |     700 |
| panda   | mvt      |      699 |     699 |     700 |
| fetch   | capt     |      672 |     679 |     700 |
| fetch   | mvt      |      669 |     679 |     700 |

Mean local speedups across the three robots were 7.71× for filtering, 178.88× for construction, 1.34× for planning, and 6.45× end to end. The corresponding paper headline speedups were 3.63×, 220.48×, 1.94×, and 7.71× on its desktop CPU.
