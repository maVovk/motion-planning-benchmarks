"""Panda at 31 mm. Keep a worker per Python process, with calls under the GIL."""
import numpy as np
import vamp
from vamp import pointcloud as pc

import cv_ext

worker = cv_ext.PandaFilter()


def regular(problem):
    raw = pc.problem_to_pointcloud(problem, 10000)
    env = vamp.Environment()
    filtered, ft, bt = worker.add(env, np.ascontiguousarray(raw, dtype=np.float32))
    return env, raw, filtered, ft, bt


def lists(problem):
    """Preserve both of the original Python list return types."""
    env, raw, filtered, ft, bt = regular(problem)
    return env, raw.tolist(), filtered.tolist(), ft, bt


if __name__ == '__main__':
    from bench import run
    run([regular], 1, 'regular.csv')
