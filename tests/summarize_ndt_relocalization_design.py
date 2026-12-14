"""Summarize standalone NDT design experiment CSV on stdout."""
import csv
import math
import sys


def quantile(values, q):
    return sorted(values)[math.ceil(len(values) * q) - 1] if values else float('nan')


with open(sys.argv[1]) as stream:
    rows = list(csv.DictReader(stream))

print('| variant | accepted correct / matchable | false accepts / all | false accepts / accepted '
      '| accepted error p50 m / deg | accepted error p95 m / deg | calls p50 | total iterations p50 '
      '| final iterations p50 | ms p50 / p95 / p99 | outside with eligible candidate |')
print('|' + '---|' * 11)
for variant in sorted({r['variant'] for r in rows}):
    cases = [r for r in rows if r['variant'] == variant]
    accepted = [r for r in cases if r['accepted'] == '1']
    good = sum(r['correct'] == '1' for r in accepted)
    bad = len(accepted) - good
    matchable = sum(r['scene'] != '3' for r in cases)
    ms = [float(r['ms']) for r in cases]

    def errors(q):
        return ' / '.join(f'{quantile([float(r[k]) for r in accepted], q):.3f}'
                          for k in ('error_m', 'error_deg'))

    counts = [quantile([int(r[k]) for r in cases], .5)
              for k in ('calls', 'iterations', 'final_iterations')]
    outside = sum(r['grid_best_outside'] == r['eligible_alternative'] == '1' for r in cases)
    print(f'| {variant} | {good}/{matchable} | {bad}/{len(cases)} | {bad}/{len(accepted)} '
          f'| {errors(.5)} | {errors(.95)} | {counts[0]} | {counts[1]} | {counts[2]} '
          f'| {quantile(ms,.5):.2f} / {quantile(ms,.95):.2f} / {quantile(ms,.99):.2f} | {outside} |')

for variant in sorted({r['variant'] for r in rows}):
    print(variant, [(scene, sum(r['accepted'] == r['correct'] == '1' for r in subset),
                     sum(r['accepted'] == '1' and r['correct'] == '0' for r in subset))
                    for scene in range(4)
                    if (subset := [r for r in rows if r['variant'] == variant and
                                   int(r['scene']) == scene])])
