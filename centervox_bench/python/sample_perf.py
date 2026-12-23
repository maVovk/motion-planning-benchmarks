"""Profile whole Python calls, including object cleanup, on one tenth of each category."""
import sys
from bench import groups, stock
from regular import regular
from experiment import compact

fn = {'stock':stock, 'regular':regular, 'compact':compact}[sys.argv[1]]
samples = [p for problems in groups.values() for p in problems[::10]]
assert len(samples) == 70
count = 0
for _ in range(2):
    for problem in samples:
        count += len(fn(problem)[2])
print(count)
