"""Измеряем время создания Environment в Python для задачи Panda, уже загруженной в память."""
import csv
import hashlib
import pickle
import random
from time import perf_counter_ns as now

import numpy as np
import vamp
from vamp import pointcloud as pc

r_min, r_max = vamp.panda.min_max_radii()
with open('../../vcc-reproduction/vamp-vcc/resources/panda/problems.pkl', 'rb') as f:
    groups = pickle.load(f)['problems']
scenes = [(name, p) for name, problems in groups.items() for p in problems]
assert len(scenes) == 700

def stock(problem):
    return pc.problem_dict_to_pointcloud_centervox(
        'panda', r_min, r_max, 'mvt', problem, 10000, .031)

def digest(filtered):
    return hashlib.sha256(np.asarray(filtered, dtype=np.float32).tobytes()).hexdigest()

def validity(problem,env):
    states = [problem["start"], *problem["goals"], [0.0]*7]
    return "".join(str(int(vamp.panda.validate(q,env))) for q in states)

def run(methods, passes, path):
    with open(path, 'w', buffering=1) as out:
        writer = csv.writer(out)
        writer.writerow('scene index pass method raw kept total_ns filter_ns build_ns hash validity'.split())
        for fn in methods:
            fn(scenes[0][1])
        for j in range(passes):
            order = scenes.copy()
            random.Random(42+j).shuffle(order)
            for i,(name,problem) in enumerate(order):
                for k in range(len(methods)):
                    fn = methods[(i+j+k)%len(methods)]
                    start = now()
                    env, raw, filtered, ft, bt = fn(problem)
                    elapsed = now()-start
                    writer.writerow([name,problem['index'],j,fn.__name__,len(raw),len(filtered),
                                     elapsed,ft,bt,digest(filtered),validity(problem,env)])
                    del env, raw, filtered

if __name__ == '__main__':
    run([stock], 1, 'baseline.csv')
