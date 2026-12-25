"""Panda, воксели 31 мм. В каждом процессе Python используем один фильтр и вызываем его под GIL."""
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
    """Возвращаем оба облака точек в виде списков Python, как в исходной реализации."""
    env, raw, filtered, ft, bt = regular(problem)
    return env, raw.tolist(), filtered.tolist(), ft, bt


if __name__ == '__main__':
    from bench import run
    run([regular], 1, 'regular.csv')
