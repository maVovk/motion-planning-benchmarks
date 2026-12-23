"""Generate benchmark inputs and two standalone upstream headers from vamp-vcc."""
import ast
import sys
import tarfile
from pathlib import Path

import numpy as np
import yaml

root = Path(sys.argv[1]).resolve()
source = root / 'src/impl/vamp/collision/filter_centervox.hh'
header = source.read_text()
assert 'using Point = std::array<float, 3>;' in (source.parent/'math.hh').read_text()
prefix = """#include <array>
#include <iostream>
#include <limits>
#include <cstdlib>
namespace vamp::collision {using Point=std::array<float,3>;}
"""
header = '\n'.join(line for line in header.splitlines() if not line.startswith('#include <vamp/'))
Path('base.hh').write_text(prefix + header)
lazy = header.replace('namespace vamp::collision', 'namespace lazy').replace(
    'struct Voxel {', 'using Point = vamp::collision::Point; struct Voxel {')
assert lazy.count('std::memset(hierarchy_pool.get(),') == 1
Path('lazy.hh').write_text(prefix.replace('vamp::collision', 'lazy') + '\n'.join(
    line for line in lazy.splitlines() if 'std::memset(hierarchy_pool.get(),' not in line))

if "--headers-only" in sys.argv:
    sys.exit(0)

# Load the repository's scene and point sampling functions without building VAMP bindings.
sys.path.insert(0, str(root/'src/vamp'))
from transformations import (identity_matrix, translation_matrix, quaternion_matrix, translation_from_matrix,
                             quaternion_from_matrix, euler_from_matrix, concatenate_matrices)

for path, last in [(root/'resources/problem_tar_to_pkl_json.py', 'load_moveit_yaml_scene'),
                   (root/'src/vamp/pointcloud.py', 'problem_to_pointcloud')]:
    module = ast.parse(path.read_text())
    for node in module.body:
        if isinstance(node, ast.FunctionDef):
            exec(compile(ast.Module(body=[node], type_ignores=[]), str(path), 'exec'))
            if node.name == last:
                break

Path('all').mkdir(exist_ok=True)
with tarfile.open(root/'resources/panda/problems.tar.bz2') as scenes:
    inputs = {m.name: scenes.extractfile(m).read().decode() for m in scenes
              if m.isfile() and Path(m.name).match('*/scene*.yaml')}
for name, raw in inputs.items():
    scene = yaml.load(raw, Loader=yaml.CSafeLoader)
    path = Path(name)
    pc = problem_to_pointcloud(load_moveit_yaml_scene(scene), 10000)
    pc.astype('float32').tofile(Path('all') / f'{path.parent.name}_{path.stem}.bin')
