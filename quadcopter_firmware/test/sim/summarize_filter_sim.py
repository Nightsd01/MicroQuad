#!/usr/bin/env python3
"""Table of one scenario set from the files run_filter_sim.py wrote.

usage: summarize_filter_sim.py <set> <columns> [result dir ...]
  columns     comma list of RES keys, e.g. tilt_max,yaw_max,alt_max,velz_max: printed as median / worst noise
              sequence over the scenario's scoring window. rms:<key> prints the median only; D:<key> sums a DIAG
              key (a filter counter such as state_resets, range_rejects) over the noise sequences.
  result dir  default out/filter; give two (for example the results of two builds, written with --out) to see
              them side by side
"""
import os, statistics as st, sys
HERE = os.path.dirname(os.path.abspath(__file__))
setname = sys.argv[1]; cols = sys.argv[2].split(',')
roots = sys.argv[3:] or [os.path.join(HERE, 'out', 'filter')]
def load(root, tag):
    p = os.path.join(root, setname, tag + '.txt')
    if not os.path.exists(p): return None
    R, D = {}, []
    for line in open(p).read().splitlines()[1:]:
        kv = dict(x.split('=', 1) for x in line.split()[1:] if '=' in x)
        if line.startswith('RES'): R.setdefault(kv['win'], []).append(kv)
        elif line.startswith('DIAG'): D.append(kv)
    return R, D
def fmt(x):
    if abs(x) >= 1e8: return 'NONFIN'
    return ('%.0f' % x) if abs(x) >= 100 else ('%.1f' % x) if abs(x) >= 10 else ('%.3f' % x)
def cell(R, D, win, c):
    if c.startswith('D:'):
        k = c[2:]
        return str(sum(int(float(d[k])) for d in D if k in d)) if D and all(k in d for d in D) else '-'
    W = R.get(win, [])
    if not W: return 'nodata'
    if c.startswith('rms:'): return fmt(st.median(abs(float(k[c[4:]])) for k in W))
    v = [abs(float(k[c])) for k in W]
    return fmt(st.median(v)) + '/' + fmt(max(v))
print('set %s: %s   (median/worst noise sequence over the scoring window)' % (setname, ' | '.join(cols)))
for line in open(os.path.join(HERE, 'scenarios', setname + '.txt')):
    line = line.strip()
    if not line or line.startswith('#'): continue
    tag, win, params = [x.strip() for x in line.split('|', 2)]
    for root in roots:
        r = load(root, tag)
        label = os.path.basename(os.path.normpath(root)) if len(roots) > 1 else ''
        if r is None: print('%-24s %-10s (no file)' % (tag, label)); continue
        print('%-24s %-10s %s   n=%d' % (tag, label, ' | '.join(cell(r[0], r[1], win, c) for c in cols), len(r[0].get(win, []))))
