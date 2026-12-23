"""Label perf samples with measured Python phase intervals on CLOCK_MONOTONIC."""
import csv
import re
import sys
from bisect import bisect_right

with open(sys.argv[1]) as f:
    spans = list(csv.DictReader(f))
starts = [int(s['start_ns']) for s in spans]
assert len(starts) and starts == sorted(starts)
keep = False
for line in sys.stdin:
    if line.startswith('\t') or not line.strip():
        if keep:
            print(line, end='')
        continue
    keep = False
    m = re.match(r'^python\s+(\d+)\s+(\d+)\.(\d{9}):\s+2000003 cycles:u:', line)
    if not m:
        continue
    ns = int(m[2] + m[3])
    i = bisect_right(starts, ns)-1
    if i >= 0 and ns < int(spans[i]['end_ns']):
        keep = True
        # The first frame is a phase label. All remaining frames come from perf.
        print(f"{spans[i]['phase']} {m[1]} {m[2]}.{m[3]}: 1 cycles:u:")
