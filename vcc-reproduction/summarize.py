"""Summarize timings in milliseconds against VCC Tables I and III."""
import argparse
from pathlib import Path
import pandas as pd

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("results", nargs="?", type=Path, default=Path(__file__).resolve().parent / "results")
results = parser.parse_args().results
paper = {
    "ur5": [(8.99, 11.04, 1.26), (2.54, .14, .96)],
    "panda": [(8.28, 9.90, 1.22), (2.36, .12, .99)],
    "fetch": [(10.61, 79.28, 98.60), (2.75, .15, 29.89)],
}
paper_sd = {
    "ur5": [(3.25, 4.47, 3.02), (.92, .04, 2.13)],
    "panda": [(3.56, 5.28, 1.86), (.85, .05, 1.39)],
    "fetch": [(4.23, 39.32, 161.89), (1.02, .06, 64.73)],
}
stages = ["filter", "build", "plan"]
timings, speedups, scenes, counts = [], [], [], []
for robot, reference in paper.items():
    frames = []
    for method, ref, deviations in zip(("capt", "mvt"), reference, paper_sd[robot]):
        frame = pd.read_csv(results / f"{robot}-{method}.csv").set_index(["scene", "index"])
        assert frame.index.is_unique and frame.groupby(level=0).size().tolist() == [100] * 7
        frames.append(frame)
        counts.append([robot, method, int(frame.solved.sum()), int(frame.valid.sum()), len(frame)])
        for stage, paper_mean, paper_std in zip(stages, ref, deviations):
            cohort = frame.valid.eq(1) if stage != "plan" else frame.solved.eq(1)
            values = frame.loc[cohort, f"{stage}_ns"] / 1e6
            assert values.notna().all()
            timings.append([robot, method, stage, len(values), values.mean(), values.std(), paper_mean, paper_std])
    capt, mvt = frames
    assert capt.index.equals(mvt.index) and capt.valid.equals(mvt.valid)
    assert capt.raw_points.equals(mvt.raw_points)
    paired = capt.solved.eq(1) & mvt.solved.eq(1)
    ratios = []
    for stage in stages:
        cohort = paired if stage == "plan" else capt.valid.eq(1)
        column = f"{stage}_ns"
        ratios.append(capt.loc[cohort, column].mean() / mvt.loc[cohort, column].mean())
    totals = []
    for method, frame in zip(("capt", "mvt"), frames):
        values = frame.loc[paired, ["filter_ns", "build_ns", "plan_ns", "simplify_ns"]].sum(
            axis=1, min_count=4
        ) / 1e6
        assert values.notna().all()
        totals.append(values.mean())
        for scene, group in values.groupby(level=0):
            scenes.append([robot, method, scene, len(group), group.mean(), group.quantile(.95)])
    speedups.append([robot, *ratios, *(a / b for a, b in zip(*reference)), *totals, totals[0] / totals[1], int(paired.sum())])

tables = {
    "paper-comparison": pd.DataFrame(timings, columns=[
        "Robot", "Method", "Stage", "N", "Local mean (ms)", "Local SD (ms)", "Paper mean (ms)", "Paper SD (ms)"
    ]),
    "speedups": pd.DataFrame(speedups, columns=[
        "Robot", "Local filter", "Local build", "Local plan", "Paper filter", "Paper build", "Paper plan",
        "CAPT end-to-end (ms)", "VCC end-to-end (ms)", "Local end-to-end", "Paired solved"
    ]),
    "end-to-end-scenes": pd.DataFrame(scenes, columns=["Robot", "Method", "Scene", "N", "Mean (ms)", "P95 (ms)"]),
    "coverage": pd.DataFrame(counts, columns=["Robot", "Method", "Solved", "Valid", "Total"]),
}
for name, table in tables.items():
    table.to_csv(results / f"{name}.csv", index=False)
    if name != "end-to-end-scenes":
        print(table.to_markdown(index=False, floatfmt=".3f"), end="\n\n")
local = tables["speedups"].filter(regex="^Local").mean()
print(
    f"Mean local speedups across the three robots were {local['Local filter']:.2f}× for filtering, "
    f"{local['Local build']:.2f}× for construction, {local['Local plan']:.2f}× for planning, "
    f"and {local['Local end-to-end']:.2f}× end to end. The corresponding paper headline speedups "
    "were 3.63×, 220.48×, 1.94×, and 7.71× on its desktop CPU."
)
