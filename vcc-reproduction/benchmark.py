"""Run the public VCC RRT-Connect benchmark and save per-problem timings."""
import argparse
import csv
import pickle
from pathlib import Path

import vamp
from vamp import pointcloud

ROOT = Path(__file__).resolve().parent


def run(robot, method, output):
    module, plan, settings, simplification = vamp.configure_robot_and_planner_with_kwargs(
        robot, "rrtc", max_iterations=1_000_000, max_samples=1_000_000
    )
    sampler = module.halton()
    r_min, r_max = module.min_max_radii()
    with (ROOT / "vamp-vcc" / "resources" / robot / "problems.pkl").open("rb") as file:
        scenes = pickle.load(file)["problems"]
    fields = (
        "scene", "index", "valid", "solved", "raw_points", "filtered_points",
        "filter_ns", "build_ns", "plan_ns", "simplify_ns", "iterations",
    )
    with output.open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()
        for scene, problems in scenes.items():
            for problem in problems:
                row = dict(scene=scene, index=problem["index"], valid=int(problem["valid"]))
                if problem["valid"]:
                    if method == "capt":
                        env, raw, filtered, filter_ns, build_ns = pointcloud.problem_dict_to_pointcloud(
                            robot, r_min, r_max, "capt", problem, 10_000, 0.02, True
                        )
                    else:
                        env, raw, filtered, filter_ns, build_ns = pointcloud.problem_dict_to_pointcloud_centervox(
                            robot, r_min, r_max, "mvt", problem, 10_000, 0.031
                        )
                    sampler.reset()
                    result = plan(problem["start"], problem["goals"], env, settings, sampler)
                    row.update(
                        solved=int(result.solved), raw_points=len(raw), filtered_points=len(filtered),
                        filter_ns=filter_ns, build_ns=build_ns, plan_ns=result.nanoseconds,
                        iterations=result.iterations,
                    )
                    if result.solved:
                        simple = module.simplify(result.path, env, simplification, sampler)
                        row["simplify_ns"] = simple.nanoseconds
                writer.writerow(row)
            file.flush()
            print(f"{robot} {method} {scene} completed ({len(problems)} problems)", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robot", choices=("ur5", "panda", "fetch"))
    parser.add_argument("method", choices=("capt", "mvt"))
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    run(args.robot, args.method, args.output)
