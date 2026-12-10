#!/usr/bin/env python3
"""Runs the landing simulator over its scenarios and writes one table: out/landing.txt.

usage: run_landing_sim.py [--check | --update-reference] [--out FILE] [--builds "label:binary args;..."] [sections]

  --builds   default "time-only:landing_sim hook=1;current:landing_sim" (hook=1: the detector held off for a time
             only, as before the confirmation rule; no hook argument: as main.cpp is). Binaries are in bin/.
  sections   comma list of section letters (A,A2,B,C,D,E,F,G,H); default all
  --check    afterwards compare the table with reference/landing_sim.txt

Per scenario and build: in how many runs LANDED was declared (and when after touchdown), in how many of them the
vehicle was more than 0.30 m above the surface at that moment (a motor stop in the air), how often it left the
ground again, and the greatest height after the descent began.
"""
import concurrent.futures as cf, os, re, subprocess, sys
HERE = os.path.dirname(os.path.abspath(__file__))
args = sys.argv[1:]
check = '--check' in args; update = '--update-reference' in args
args = [a for a in args if a not in ('--check', '--update-reference')]
opt = {'--out': os.path.join(HERE, 'out', 'landing.txt'), '--builds': 'time-only:landing_sim hook=1;current:landing_sim'}
for k in list(opt):
    if k in args:
        i = args.index(k); opt[k] = args[i + 1]; del args[i:i + 2]
REF = os.path.join(HERE, 'reference', 'landing_sim.txt')
default = opt['--builds'] == 'time-only:landing_sim hook=1;current:landing_sim' and not args
if (check or update) and not default:
    sys.exit('--check and --update-reference need the default builds and every section')
builds = [b.split(':', 1) for b in opt['--builds'].split(';')]
only = args[0] if args else ''
S = []
def add(sec, label, args): S.append((sec, label, args))
one = 'bad_val=0.2'
# A, A2: false samples, then the rangefinder is silent   B, C: false readings that end / that are mixed in
# D: the edge of a table   E: jumps the filter fuses   F, G: ordinary landings, and landings onto something
add('A','8 m, surface out of range, ONE false sample 0.20 m, stick 110','T=45 alt=8 t_desc=25 stick_desc=110 bad_t0=25 bad_dur=0.05 '+one)
for n,d in ((1,0.05),(2,0.10),(3,0.15)):
    add('A','5 m, surface out of range, %d false sample(s), stick 110'%n,'T=45 alt=5 t_desc=25 stick_desc=110 bad_t0=25 bad_dur=%g %s'%(d,one))
add('A','8 m, ONE false sample, stick 105','T=45 alt=8 t_desc=25 stick_desc=105 bad_t0=25 bad_dur=0.05 '+one)
add('A','1.3 m, rangefinder invalid from 24 s, one false sample at 25 s, stick 110','T=45 t_desc=25 stick_desc=110 drop_t0=24 drop_dur=30 bad_t0=25 bad_dur=0.05 '+one)
add('A','3 m, rangefinder invalid, one sample 0.25 m, stick 105','T=45 alt=3 t_desc=25 stick_desc=105 drop_t0=24 drop_dur=30 bad_t0=25 bad_dur=0.05 bad_val=0.25')
add('A','8 m, descending 0.7 m/s, false sample at 27 s, stick eased to 110 at 28 s','T=45 alt=8 t_desc=25 stick_desc=60 t_ease=28 stick_ease=110 bad_t0=27 bad_dur=0.05 '+one)
add('A','8 m, ONE false sample at 25 s, stick centred until 35 s, then 110','T=50 alt=8 t_desc=35 stick_desc=110 bad_t0=25 bad_dur=0.05 '+one)
for d in (0.15,0.6,1.0,2.0,2.4,2.7,3.0,4.0):
    add('A2','1.3 m, false 0.20 m for %.2f s, then NO rangefinder, stick 110'%d,'T=45 t_desc=25 stick_desc=110 drop_t0=25 drop_dur=30 bad_t0=25 bad_dur=%g %s'%(d,one))
for d in (1.0,1.5,2.0,2.5,3.0,3.5,4.0,6.0):
    add('B','1.3 m, false 0.20 m for %.1f s, then true again, stick 110'%d,'T=32 stick_desc=110 bad_t0=20 bad_dur=%g %s'%(d,one))
for p in (0.5,0.7,0.9,0.95):
    add('C','1.3 m, false 0.20 m in %.0f %% of samples for 8 s, stick 110'%(100*p),'nseeds=32 T=32 stick_desc=110 bad_t0=20 bad_dur=8 bad_val=0.2 bad_p=%g'%p)
for p in (0.5,0.8,0.9,0.95,0.98):
    add('D','0.25 m over a table, past its edge, table still in %.0f %% of samples for 10 s, stick 105'%(100*p),'nseeds=32 T=34 alt=1.05 stick_desc=105 surf_t0=6 surf_h=0.8 surf_dur=14 surf_end_mix_p=%g surf_end_mix_dur=10'%p)
for d in (1.0,1.2,1.5,2.0,3.0):
    add('E','false 0.20 m for %.1f s starting after a 0.40 s gap (fused unjudged), stick 110'%d,'T=32 stick_desc=110 bad_t0=20 bad_val=0.2 bad_dur=%g drop_t0=19.62 drop_dur=0.36'%d)
for d in (1.0,1.2,1.5,2.0,3.0):
    add('E','false 0.20 m for %.1f s starting 0.3 s after a dropout (gate not yet active), stick 110'%d,'T=32 stick_desc=110 bad_t0=20 bad_val=0.2 bad_dur=%g drop_t0=19.0 drop_dur=0.72'%d)
for p in (0,0.02,0.05,0.10):
    add('F','LANDING from 1.3 m, stick 60, %.0f %% of rangefinder samples 1.0 m off'%(100*p),'nseeds=32 T=50 stick_desc=60 out_p=%g out_m=1.0'%p)
add('F','LANDING, stick 90 (0.3 m/s)','T=50 stick_desc=90')
add('F','LANDING from 8 m (barometer-only above 4 m), stick 60','T=60 alt=8 t_desc=25 stick_desc=60')
for b in (0.15,0.30):
    add('F','LANDING, rangefinder blind below %.2f m'%b,'T=40 stick_desc=60 blind=%g'%b)
for t0,H in ((19.0,1.0),(20.0,1.0),(20.3,1.0),(20.3,0.7)):
    add('G','LANDING onto a platform %.1f m high that comes under the vehicle at %.1f s (descent from 20 s)'%(H,t0),'T=40 stick_desc=60 surf_t0=%g surf_h=%g'%(t0,H))
add('G','same (1.0 m at 20.3 s), pilot centres the stick 2.0 s after touchdown','T=40 stick_desc=60 surf_t0=20.3 surf_h=1.0 center_after_touch=2.0')
add('G','same (1.0 m at 20.3 s), pilot centres the stick 4.0 s after touchdown','T=40 stick_desc=60 surf_t0=20.3 surf_h=1.0 center_after_touch=4.0')
add('G','same (1.0 m at 20.3 s), rangefinder blind below 0.15 m','T=40 stick_desc=60 surf_t0=20.3 surf_h=1.0 blind=0.15')
add('G','same (1.0 m at 20.3 s), 5 % of samples 1.0 m off while standing','nseeds=32 T=60 stick_desc=60 surf_t0=20.3 surf_h=1.0 out_p=0.05 out_m=1.0 out_ground_only=1')
# H: a rangefinder that delivers nothing with the vehicle standing (blind below 0.04 m), and what follows
add('H', 'LANDING, blind below 0.04 m', 'T=45 stick_desc=60 blind=0.04')
add('H', 'LANDING, blind, something 0.8 m high under the vehicle for 0.6 s during the descent', 'T=45 stick_desc=60 surf_t0=20.0 surf_h=0.8 surf_dur=0.6 blind=0.04')
for drift, rmax in ((1.0, 1.5), (0.8, 1.5), (1.0, 2.0)):
    add('H', 'LANDING from 8 m, blind, rangefinder range %.1f m, barometer drifted %.1f m' % (rmax, drift),
        'T=60 alt=8 t_desc=25 stick_desc=60 blind=0.04 range_max=%g baro_drift=0.05 baro_drift_t0=3 baro_drift_max=%g' % (rmax, drift))
add('H', 'LANDING, blind, barometer 0.5 m low close to the ground', 'T=45 stick_desc=60 blind=0.04 baro_ge=-0.5')
for stick in (200, 255):
    add('H', 'LANDING onto a platform, blind, stick up to %d 17 s after touchdown without disarming' % stick,
        'T=70 stick_desc=60 surf_t0=20.3 surf_h=1.0 blind=0.04 t_up2=38 stick_up2=%d' % stick)
if only: S[:] = [s for s in S if s[0] in only.split(',')]
rx = re.compile(r'LANDED in\s+(\d+) of (\d+) runs(?: \(([-0-9.]+)\.\.([-0-9.]+) s, mean ([-0-9.]+), after [a-z_ ]+\))?; MORE THAN 0.30 m UP in (\d+); IN THE AIR in (\d+) \(up to ([0-9.]+) m\); never (\d+); lifted off again (\d+); max height ([0-9.]+) m; hardest impact ([0-9.]+) m/s')
rx2 = re.compile(r'after t_up2 left the ground in [^)]*\)')
def run(job):
    i, j = job
    sec, label, a = S[i]; name, cmd = builds[j]
    c = cmd.split(); binary = os.path.join(HERE, 'bin', c[0])
    if not os.path.exists(binary): sys.exit(binary + ' does not exist: run ./build.sh first')
    full = [binary] + c[1:] + ['quiet=1'] + (['nseeds=16'] if 'nseeds' not in a else []) + a.split()
    r = subprocess.run(full, capture_output=True, text=True).stdout
    m = rx.search(r)
    if not m: return (i, j, 'PARSE? ' + r.strip()[-200:])
    n, N, t0, t1, tm, up30, air, airmax, never, rel, maxh, imp = m.groups()
    t = '%s/%s' % (n, N)
    if t0 is not None: t += ' in %s..%s s' % (t0, t1)
    t += '; >0.3 m up: %s' % up30
    if int(air): t += ' (up to %s m)' % airmax
    if int(rel): t += '; lifted off again: %s' % rel
    t += '; max height %s m' % maxh
    m2 = rx2.search(r)
    if m2: t += '; ' + m2.group(0)
    return (i, j, t)
jobs = [(i, j) for i in range(len(S)) for j in range(len(builds))]
res = {}
with cf.ThreadPoolExecutor(max_workers=10) as ex:
    for i, j, t in ex.map(run, jobs): res[(i, j)] = t
os.makedirs(os.path.dirname(opt['--out']), exist_ok=True)
with open(opt['--out'], 'w') as f:
    last = None
    for i, (sec, label, a) in enumerate(S):
        if sec != last: f.write('\n===== section %s =====\n' % sec); last = sec
        f.write('%s   [%s]\n' % (label, a))
        for j, (name, cmd) in enumerate(builds): f.write('    %-9s LANDED %s\n' % (name, res[(i, j)]))
print('%d runs -> %s' % (len(jobs), opt['--out']))
if update:
    open(REF, 'w').write(open(opt['--out']).read()); print('reference rewritten: ' + REF)
if check:
    a = open(REF).read().split('\n'); b = open(opt['--out']).read().split('\n')
    diff = [(x, y) for x, y in zip(a, b) if x != y]
    for x, y in diff[:20]: print('  reference: ' + x.strip() + '\n  now:       ' + y.strip())
    print('%d lines differ from the reference' % (len(diff) + abs(len(a) - len(b))))
    sys.exit(1 if diff or len(a) != len(b) else 0)
