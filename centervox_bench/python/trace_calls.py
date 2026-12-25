"""Записываем время этапов обработки сцен Panda для perf script --clockid mono."""
import csv
import sys
from time import monotonic_ns

from bench import digest, groups, np, pc, r_max, vamp
from regular import worker


def trace(problem, method):
    start = monotonic_ns()
    samples = pc.problem_to_pointcloud(problem, 10000)
    sampled = monotonic_ns()
    if method == 'stock':
        raw = samples.tolist()
        del samples
        listed = monotonic_ns()
        origin = pc.ROBOT_FIRST_JOINT_LOCATIONS['panda']
        radius = pc.ROBOT_MAX_RADII['panda']
        lo, hi = np.asarray(origin)-radius, np.asarray(origin)+radius
        points, ft = pc.filter_pointcloud_centervox(raw, .031, radius, origin, lo, hi)
        filtered = monotonic_ns()
        env = vamp.Environment()
        bt = env.add_pointcloud_mvt(points, r_max, lo, hi, pc.POINT_RADIUS)
        end = monotonic_ns()
        phases = [('tolist', listed), ('filter_binding', filtered), ('add_mvt', end)]
    else:
        raw = samples
        env = vamp.Environment()
        xyz = np.ascontiguousarray(raw, dtype=np.float32)
        converted = monotonic_ns()
        add = worker.add_compact if method == 'compact' else worker.add
        points, ft, bt = add(env, xyz)
        del xyz
        built = monotonic_ns()
        phases = [('float32_input', converted), ('fused_binding', built)]
        if method == 'lists':
            raw, points = raw.tolist(), points.tolist()
            phases.append(('return_lists', monotonic_ns()))
    return env, raw, points, ft, bt, start, [('sampling', sampled), *phases]


method = sys.argv[1]
assert method in ('stock', 'regular', 'compact', 'lists')
problems = [(name, p) for name, group in groups.items() for p in group[::10]]
assert len(problems) == 70
trace(problems[0][1], method)
with open(f'flamegraphs/{method}.csv', 'w') as f:
    writer = csv.writer(f, lineterminator="\n")
    writer.writerow('pass scene index phase start_ns end_ns'.split())
    for iteration in range(2):
        for name, p in problems:
            env, raw, points, ft, bt, start, phases = trace(p, method)
            for phase, end in phases:
                writer.writerow([iteration, name, p['index'], phase, start, end])
                start = end
            print(name, p['index'], digest(points))
            del env, raw, points
