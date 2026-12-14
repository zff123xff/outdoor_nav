"""Summarize matched perf probe entry/exit events by thread in milliseconds."""
import collections
import math
import re
import sys

events = re.compile(r'(\d+)\s+(\d+\.\d+):\s+\w+:rpp_(\w+)_(begin|end):')
samples = collections.defaultdict(list)
pending = {}
bad = 0
for line in sys.stdin:
    match = events.search(line)
    if not match:
        continue
    tid, stamp, stage, edge = match.groups()
    key = tid, stage
    if edge == 'begin':
        bad += key in pending
        pending[key] = float(stamp)
    elif key in pending:
        samples[stage].append(1000 * (float(stamp) - pending.pop(key)))
    else:
        bad += 1
print('stage n P50_ms P95_ms P99_ms max_ms')
for stage, data in sorted(samples.items()):
    data.sort()
    print(stage, len(data), *(f'{data[math.ceil(p * len(data))-1]:.4f}'
                              for p in (.5, .95, .99, 1.)))
print('unpaired', bad + len(pending), file=sys.stderr)
if not samples or bad or pending:
    sys.exit(1)
