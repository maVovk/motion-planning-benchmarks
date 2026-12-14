"""Regression checks for the default workload and the installed VAMP extension."""
import argparse
import json
from pathlib import Path

import numpy as np
import vamp
from vamp import pointcloud as pc

ROOT = Path(__file__).resolve().parent / "pointcloud-diversity"
# Indices among the first 1024 Halton samples after self-collision rejection.
SCDF_WITNESS = {"ur5": 134, "panda": 754}
CENTER_WITNESSES = {"ur5": [154], "panda": [129, 204, 328, 513, 616, 667], "fetch": []}


def clear(robot, q, points):
    for sphere in robot.fk(q):
        distances = np.sum((points - sphere.position) ** 2, axis=1)
        if np.any(distances <= (sphere.r + pc.POINT_RADIUS) ** 2):
            return False
    return True


def check(entry, full):
    name = entry["robot"]
    robot = getattr(vamp, name)
    sampler = robot.halton()
    samples = [sampler.next().copy() for _ in range(1024)]
    qs = [q for q in samples if robot.validate(q)]
    origin = np.array(pc.ROBOT_FIRST_JOINT_LOCATIONS[name])
    radius = pc.ROBOT_MAX_RADII[name]
    lo, hi = origin - radius, origin + radius
    rmin, rmax = robot.min_max_radii()
    width = int(2 * radius / (rmax + pc.POINT_RADIUS))
    clouds = np.load(ROOT / entry["file"])
    assert clouds.shape == (21, entry["points_per_cloud"], 3)
    assert clouds.dtype == np.float32 and np.isfinite(clouds).all()
    if entry["mode"] == "sweep":
        original = np.load(ROOT / entry["file"].replace("-sweep.npy", ".npy"), mmap_mode="r")
        np.testing.assert_array_equal(clouds[0], original[0])
        np.testing.assert_array_equal(clouds[-1], clouds[0] + np.float32(entry["translation_m"]))
    elif name in SCDF_WITNESS:
        points, _ = pc.filter_pointcloud(clouds[0], .02, radius, origin, lo, hi, True)
        q = qs[SCDF_WITNESS[name]]
        env = vamp.Environment()
        env.add_pointcloud(points, rmin, rmax, pc.POINT_RADIUS)
        assert not clear(robot, q, np.asarray(points)) and not robot.validate(q, env), name

    churn = []
    previous = clouds[0]
    witnesses = CENTER_WITNESSES[name]
    indices = range(len(qs)) if full else sorted(set(range(8)).union(witnesses))
    for i, (frame, meta) in enumerate(zip(clouds, entry["frames"], strict=True)):
        changed = np.any(frame != clouds[0], axis=1)
        assert changed.sum() == meta["changed_points"] == len(frame) * i // 20
        assert np.any(frame != previous, axis=1).sum() == meta["changed_since_previous"]
        np.testing.assert_array_equal(frame[changed], clouds[-1, changed])
        previous = frame
        points, _ = pc.filter_pointcloud_centervox(frame, .031, radius, origin, lo, hi)
        capt, mvt = vamp.Environment(), vamp.Environment()
        capt.add_pointcloud(points, rmin, rmax, pc.POINT_RADIUS)
        mvt.add_pointcloud_mvt(points, rmax, lo, hi, pc.POINT_RADIUS)
        xyz = np.asarray(points, dtype=np.float32)
        cells = set(map(tuple, ((xyz - lo.astype("f")) * np.float32(width / (2 * radius))).astype(int)))
        if i:
            churn.append(len(cells ^ last))
        last = cells
        for j in indices:
            q = qs[j]
            a, b = robot.validate(q, capt), robot.validate(q, mvt)
            if a != b or j in witnesses or j == 0:
                expected = clear(robot, q, xyz)
                assert a == b == expected, (entry["file"], i, j, a, b, expected)
    print(entry["file"], len(indices) * len(clouds), "checks, mean cell changes", np.mean(churn), flush=True)
    return sum(churn)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--full", action="store_true", help="compare all retained Halton samples")
    args = parser.parse_args()
    entries = json.loads((ROOT / "manifest.json").read_text())["baselines"]
    totals = {(b["robot"], b["mode"]): check(b, args.full) for b in entries}
    for robot in CENTER_WITNESSES:
        assert totals[robot, "sweep"] > totals[robot, "resample"]
