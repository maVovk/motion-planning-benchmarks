"""Export the Python reference inputs once for both native methods."""
import argparse
import pickle
from pathlib import Path

import numpy as np
from vamp import pointcloud as pc


def export(robot, output, limit):
    root = Path(__file__).resolve().parents[1]
    with (root / "vamp-vcc/resources" / robot / "problems.pkl").open("rb") as source:
        scenes = pickle.load(source)["problems"]
    rows = [(scene, p) for scene, problems in scenes.items() for p in problems]
    if limit is not None:
        rows = rows[:limit]
    origin = np.asarray(pc.ROBOT_FIRST_JOINT_LOCATIONS[robot])
    radius = pc.ROBOT_MAX_RADII[robot]
    with output.open("xb") as file:
        # ASCII headers followed by native float32 blocks, no padding.
        file.write(f"VCC1 {robot} {len(rows)}\n".encode())
        np.concatenate([origin, origin - radius, origin + radius,
                        [radius, pc.POINT_RADIUS]]).astype(np.float32).tofile(file)
        for scene, p in rows:
            key = f"{scene} {p['index']}"
            if not p["valid"]:
                file.write(f"{key} 0 0 0\n".encode())
                continue
            points = pc.problem_to_pointcloud(p, 10_000)
            file.write(f"{key} 1 {len(points)} {len(p['goals'])}\n".encode())
            np.asarray([p["start"], *p["goals"]], dtype=np.float32).tofile(file)
            points.astype(np.float32).tofile(file)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robot", choices=("ur5", "panda", "fetch"))
    parser.add_argument("output", type=Path)
    parser.add_argument("--limit", type=int, help="export only the first N problems")
    args = parser.parse_args()
    if args.limit is not None and args.limit < 1:
        parser.error("--limit must be positive")
    export(args.robot, args.output, args.limit)
