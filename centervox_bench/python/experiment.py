from regular import regular, worker
import numpy as np
import vamp
from vamp import pointcloud as pc

def compact(problem):
    """Optional in-place compaction of the binding's native XYZ buffer."""
    raw = pc.problem_to_pointcloud(problem, 10000)
    env = vamp.Environment()
    filtered, ft, bt = worker.add_compact(env, np.ascontiguousarray(raw, dtype=np.float32))
    return env, raw, filtered, ft, bt

if __name__ == '__main__':
    from bench import run, stock
    run([stock, regular, compact], 3, 'paired.csv')
