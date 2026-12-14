"""Generate MotionBenchMaker point clouds with controlled point replacement.

Each frame has the same point count and row order as the initial cloud.
Resampling changes scattered rows on fixed surfaces. The spatial sweep
translates adjacent slabs of the scene laterally. Both use nested
row sets relative to frame zero, with fixed replacement coordinates.
"""
import argparse
import json
import pickle
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from vamp import pointcloud

DEFAULT_BASES = ("ur5:table_pick", "panda:bookshelf_tall", "fetch:cage")
ROBOTS = ("ur5", "panda", "fetch")


def base_spec(value):
    parts = value.split(":")
    if len(parts) not in (2, 3) or parts[0] not in ROBOTS or not parts[1]:
        raise argparse.ArgumentTypeError("expected ROBOT:SCENE or ROBOT:SCENE:INDEX")
    robot, scene = parts[:2]
    try:
        index = int(parts[2]) if len(parts) == 3 else None
    except ValueError as error:
        raise argparse.ArgumentTypeError("INDEX must be an integer") from error
    return robot, scene, index


def select_problem(datasets, robot, scene, index):
    with (datasets / robot / "problems.pkl").open("rb") as source:
        scenes = pickle.load(source)["problems"]
    if scene not in scenes:
        raise ValueError(f"{robot} has no scene {scene!r}. Available scenes: {', '.join(scenes)}")
    if index is None:
        candidates = [problem for problem in scenes[scene] if problem["valid"]]
        if candidates:
            return min(candidates, key=lambda problem: problem["index"])
    else:
        for problem in scenes[scene]:
            if problem["index"] == index:
                return problem
    raise ValueError(f"no matching instance for {robot}:{scene}:{index}")


def donor_cloud(problem, samples_per_object, seed):
    # The upstream full-scene helper always seeds NumPy with 0. Use the same
    # primitive samplers and ordering with a separate seed for replacements.
    np.random.seed(seed)
    primitives = [
        pointcloud.cylinder_to_pc(cylinder, samples_per_object)
        for cylinder in problem["cylinder"]
    ] + [
        pointcloud.box_to_pc(box, samples_per_object)
        for box in problem["box"]
    ]
    return np.vstack(primitives).astype(np.float32)


def spatial_sweep(base, robot):
    # Sweep perpendicular to the translation so each step replaces a local
    # slice with a displaced one. This models map edits, not rigid-body motion.
    origin = np.asarray(pointcloud.ROBOT_FIRST_JOINT_LOCATIONS[robot])
    offset = origin[:2] - base[:, :2].mean(axis=0, dtype=np.float64)
    axis = int(np.argmin(np.abs(offset)))
    shift = np.zeros(3, dtype=np.float32)
    shift[axis] = np.copysign(0.4, offset[axis])
    order = np.argsort(base[:, 1 - axis], kind="stable")
    return base + shift, order, shift.tolist()


def write_clouds(path, base, donor, levels, order):
    if base.shape != donor.shape or np.any(np.all(base == donor, axis=1)):
        raise ValueError("replacement sampling did not produce a distinct point for every row")
    point_count = len(base)
    clouds = np.lib.format.open_memmap(
        path, mode="w+", dtype=np.float32, shape=(len(levels), point_count, 3)
    )
    frames = []
    for frame, percent in enumerate(levels):
        changed = (point_count * percent + 50) // 100
        indices = order[:changed]
        clouds[frame] = base
        clouds[frame, indices] = donor[indices]
        frames.append({
            "frame": frame,
            "requested_percent": percent,
            "changed_points": changed,
            "changed_since_previous": changed - (frames[-1]["changed_points"] if frames else 0),
            "actual_percent": 100 * changed / point_count,
        })
    clouds.flush()
    return frames


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--datasets", type=Path, default=Path(__file__).resolve().parent / "vamp-vcc/resources",
                        help="directory containing ROBOT/problems.pkl")
    parser.add_argument("--output", type=Path, required=True, help="new directory for the workload")
    parser.add_argument("--base", type=base_spec, action="append", metavar="ROBOT:SCENE[:INDEX]",
                        help="repeat to select multiple baselines, defaults to one scene per robot")
    parser.add_argument("--percentages", type=int, nargs="+", default=range(0, 101, 5),
                        help="integer replacement levels between 0 and 100, baseline 0 is included")
    parser.add_argument("--seed", type=int, default=42, help="seed for replacement sampling and row selection")
    parser.add_argument("--samples-per-object", type=int, default=10_000)
    args = parser.parse_args()
    if args.samples_per_object <= 0 or args.seed < 0:
        parser.error("--samples-per-object must be positive and --seed must be nonnegative")
    if any(not 0 <= percent <= 100 for percent in args.percentages):
        parser.error("--percentages must be between 0 and 100")
    if args.output.exists() or args.output.is_symlink():
        parser.error(f"output already exists: {args.output}")

    levels = sorted({0, *args.percentages})
    bases = args.base or [base_spec(value) for value in DEFAULT_BASES]
    manifest = {
        "seed": args.seed,
        "samples_per_object": args.samples_per_object,
        "format": "NumPy .npy, float32 XYZ metres, axes [frame, point, coordinate]",
        "replacement": "Nested rows relative to frame 0. Resample from the same primitive or translate spatial slabs.",
        "baselines": [],
    }
    rng = np.random.default_rng(args.seed)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=args.output.parent, prefix=".diversity-") as directory:
        staging = Path(directory) / "workload"
        staging.mkdir()
        for robot, scene, index in bases:
            problem = select_problem(args.datasets, robot, scene, index)
            index = problem["index"]
            filename = f"{robot}-{scene}-{index}.npy"
            if (staging / filename).exists():
                parser.error(f"duplicate baseline: {robot}:{scene}:{index}")
            base = pointcloud.problem_to_pointcloud(problem, args.samples_per_object).astype(np.float32)
            donor_seed = int(rng.integers(1, 2**32, dtype=np.uint32))
            donor = donor_cloud(problem, args.samples_per_object, donor_seed)
            moved, sweep_order, shift = spatial_sweep(base, robot)
            for mode, target, order, translation in (
                ("resample", donor, rng.permutation(len(base)), None),
                ("sweep", moved, sweep_order, shift),
            ):
                name = filename if mode == "resample" else filename.replace(".npy", "-sweep.npy")
                frames = write_clouds(staging / name, base, target, levels, order)
                manifest["baselines"].append({
                    "robot": robot,
                    "scene": scene,
                    "problem_index": index,
                    "mode": mode,
                    "translation_m": translation,
                    "file": name,
                    "points_per_cloud": len(base),
                    "frames": frames,
                })
                print(f"{name}  {len(base):,} points × {len(frames)} frames")
        (staging / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
        staging.rename(args.output)


if __name__ == "__main__":
    main()
