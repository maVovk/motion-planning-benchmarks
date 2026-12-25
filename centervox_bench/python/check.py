"""Проверяем неполные блоки, попадание нескольких точек в один воксель, срок жизни буферов и пустые кадры."""
import numpy as np
import vamp
from regular import worker

rng = np.random.default_rng(42)
radius = 1.19
origin = [0.] * 3
lo, hi = [-radius] * 3, [radius] * 3
c = np.float32(-radius + 38.5 * .031)
a = np.array([[c + d, c, c] for d in (.009, .008, -.005, .005, .005, .002, .001, 0.)]
             + [[radius, 0., 0.], [0., .5, 0.]], dtype='f')
b = np.array([[0., .5, 0.], [.7, 0., 0.]], dtype='f')
empty = np.empty((0,3), dtype='f')
frames = [a, b, empty, a] + [rng.uniform(-1.,1.,(i,3)).astype('f') for i in range(1,66)]
retained = []
for raw in frames:
    reference, _ = vamp.filter_pointcloud_centervox(raw.tolist(), .031, radius, origin, lo, hi)
    raw.flags.writeable = False
    original = raw.tobytes()
    for fn in (worker.add, worker.add_compact):
        result, _, _ = fn(vamp.Environment(), raw)
        assert raw.tobytes() == original
        assert result.shape == (len(reference), 3)
        retained.append((result, np.asarray(reference, dtype='f').tobytes()))
for result, expected in retained:
    assert result.tobytes() == expected
print('Совпало сохранённых результатов —', len(retained))
